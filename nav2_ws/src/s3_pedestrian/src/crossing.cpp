#include <atomic>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/CylinderShape.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/conversions/builtin_interfaces.hpp>
#include <gazebo_ros/conversions/geometry_msgs.hpp>
#include <gazebo_ros/node.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "s3_pedestrian/msg/pedestrian_state.hpp"
#include "worker.hpp"

namespace s3_pedestrian
{
class Crossing : public gazebo::ModelPlugin
{
  using State = msg::PedestrianState;
  using Trigger = std_srvs::srv::Trigger;
  enum class Command { None, Start, Reset };

public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    node_ = gazebo_ros::Node::Get(sdf);
    if (!node_) {
      return;
    }
    if (sdf->HasElement("route")) {
      for (auto route = sdf->GetElement("route"); route; route = route->GetNextElement("route")) {
        workers_.emplace_back(model_->GetWorld(), route);
      }
    } else {
      origin_ = model_->WorldPose();
      speed_ = sdf->Get<double>("speed");
      distance_ = sdf->Get<double>("distance");
      state_.id = sdf->Get<unsigned int>("target_id");
    }
    auto body = model_->GetLink()->GetCollision("body");
    auto shape = body ? boost::dynamic_pointer_cast<gazebo::physics::CylinderShape>(
      body->GetShape()) : nullptr;
    if (!shape || (workers_.empty() && (!std::isfinite(speed_) || speed_ <= 0.0 ||
      !std::isfinite(distance_) || distance_ <= 0.0)))
    {
      RCLCPP_ERROR(node_->get_logger(), "Expected a body cylinder, positive speed and distance");
      return;
    }
    state_.radius = shape->GetRadius();
    // Both scenes use the Gazebo world origin and axes for their maps.
    state_.header.frame_id = "map";
    publisher_ = node_->create_publisher<State>("/s3/pedestrian_state", 10);
    start_ = make_service("/s3/start", Command::Start);
    reset_ = make_service("/s3/reset", Command::Reset);
    update_ = gazebo::event::Events::ConnectWorldUpdateEnd([this]() {update();});
  }

  void Reset() override
  {
    pending_ = Command::Reset;
  }

private:
  rclcpp::Service<Trigger>::SharedPtr make_service(const std::string & name, Command command)
  {
    // Only the simulation thread may move the model or change an episode.
    return node_->create_service<Trigger>(
      name,
      [this, command](const std::shared_ptr<Trigger::Request>,
      std::shared_ptr<Trigger::Response> out) {
        Command expected = Command::None;
        out->success = pending_.compare_exchange_strong(expected, command);
        out->message = out->success ? "Queued for next simulation step" : "Command already pending";
      });
  }

  void update()
  {
    const auto now = model_->GetWorld()->SimTime();
    auto command = pending_.exchange(Command::None);
    if (now < last_update_) {
      command = Command::Reset;
    }
    last_update_ = now;
    bool changed = command != Command::None;
    if (!workers_.empty()) {
      update_workers(now, changed);
      return;
    }
    if (changed) {
      ++state_.episode;
      state_.phase = command == Command::Start ? State::CROSSING : State::READY;
      model_->SetWorldPose(origin_);
      model_->SetLinearVel({state_.phase == State::CROSSING ? speed_ : 0.0, 0, 0});
    } else if (state_.phase == State::CROSSING &&
      model_->WorldPose().Pos().X() >= origin_.Pos().X() + distance_ - 1e-9)
    {
      auto end = origin_;
      end.Pos().X() += distance_;
      model_->SetLinearVel({0, 0, 0});
      model_->SetWorldPose(end);
      state_.phase = State::FINISHED;
      changed = true;
    }
    if (!changed && now - last_sample_ < gazebo::common::Time(0, 100000000)) {
      return;
    }
    last_sample_ = now;
    state_.header.stamp = gazebo_ros::Convert<builtin_interfaces::msg::Time>(now);
    state_.pose = gazebo_ros::Convert<geometry_msgs::msg::Pose>(model_->WorldPose());
    state_.velocity = gazebo_ros::Convert<geometry_msgs::msg::Vector3>(model_->WorldLinearVel());
    publisher_->publish(state_);
  }

  void update_workers(const gazebo::common::Time & now, bool restart)
  {
    if (restart) {
      ++state_.episode;
      state_.phase = State::CROSSING;
      started_ = now;
      for (auto & worker : workers_) {
        worker.reset();
      }
    }
    // Interpolate physical motion with the body's velocity between 50 Hz updates.
    if (!restart && now - last_motion_ < gazebo::common::Time(0, 20000000)) {
      return;
    }
    last_motion_ = now;
    const bool sample = restart || now - last_sample_ >= gazebo::common::Time(0, 100000000);
    if (sample) {
      last_sample_ = now;
      state_.header.stamp = gazebo_ros::Convert<builtin_interfaces::msg::Time>(now);
    }
    for (auto & worker : workers_) {
      worker.move((now - started_).Double());
      if (sample) {
        worker.observe(state_);
        publisher_->publish(state_);
      }
    }
  }

  std::vector<Worker> workers_;
  gazebo::common::Time started_, last_motion_;
  gazebo::physics::ModelPtr model_;
  ignition::math::Pose3d origin_;
  double speed_{0.0}, distance_{0.0};
  gazebo::common::Time last_update_, last_sample_;
  State state_;
  std::atomic<Command> pending_{Command::Reset};
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<State>::SharedPtr publisher_;
  rclcpp::Service<Trigger>::SharedPtr start_, reset_;
  gazebo::event::ConnectionPtr update_;
};

GZ_REGISTER_MODEL_PLUGIN(Crossing)
}  // namespace s3_pedestrian
