#pragma once

#include <cmath>
#include <string>

#include <gazebo/physics/Actor.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/conversions/geometry_msgs.hpp>

#include "s3_pedestrian/msg/pedestrian_state.hpp"

namespace s3_pedestrian
{
// A closed picking route with straight aisles and tangent, constant-radius turns.
// Signed speed chooses the direction. Phase is a fraction of the full circuit.
class Worker
{
public:
  Worker(const gazebo::physics::WorldPtr & world, const sdf::ElementPtr & route)
  : id_(route->Get<unsigned int>("id")),
    origin_(route->Get<ignition::math::Vector3d>("origin")),
    size_(route->Get<ignition::math::Vector3d>("size")),
    radius_(route->Get<double>("turn_radius")),
    speed_(route->Get<double>("speed")),
    phase_(route->Get<double>("phase"))
  {
    const auto suffix = std::to_string(id_);
    body_ = world->ModelByName("pedestrian_" + suffix);
    actor_ = boost::dynamic_pointer_cast<gazebo::physics::Actor>(
      world->ModelByName("worker_" + suffix));
    if (!body_ || !actor_ || !actor_->SkeletonAnimations().count("walking") ||
      radius_ <= 0 || size_.X() < 2 * radius_ || size_.Y() < 2 * radius_)
    {
      gzthrow("Invalid warehouse worker or route " + suffix);
    }
  }

  void reset()
  {
    gazebo::physics::TrajectoryInfoPtr walk(new gazebo::physics::TrajectoryInfo());
    walk->type = "walking";
    walk->duration = clip_duration_;
    actor_->SetCustomTrajectory(walk);
    actor_->Play();
  }

  void move(double elapsed)
  {
    const double width = size_.X() - 2 * radius_;
    const double height = size_.Y() - 2 * radius_;
    const double length = 2 * (width + height + M_PI * radius_);
    double s = std::fmod(phase_ * length + speed_ * elapsed, length);
    if (s < 0) {
      s += length;
    }
    double x = origin_.X() + radius_, y = origin_.Y(), yaw = 0;
    for (const double side : {width, height, width, height}) {
      const double line = std::min(s, side);
      x += line * std::cos(yaw);
      y += line * std::sin(yaw);
      s -= line;
      const double turn = std::min(s / radius_, M_PI_2);
      x += radius_ * (std::sin(yaw + turn) - std::sin(yaw));
      y += radius_ * (std::cos(yaw) - std::cos(yaw + turn));
      yaw += turn;
      s -= turn * radius_;
      if (s <= 1e-10) {
        break;
      }
    }
    if (speed_ < 0) {
      yaw += M_PI;
    }
    const double speed = std::abs(speed_);
    // The ray sensor sees the kinematic cylinder. The skeleton uses its own hip frame.
    body_->SetWorldPose({x, y, 0, 0, 0, yaw});
    body_->SetLinearVel({speed * std::cos(yaw), speed * std::sin(yaw), 0});
    actor_->SetWorldPose({x, y, 1.01, M_PI_2, 0, yaw + M_PI_2}, false, false);
    // The stock walk.dae hip travels 1.384 m per captured two-step cycle.
    const double cycles = phase_ + elapsed * speed / 1.384;
    actor_->SetScriptTime(std::fmod(cycles, 1.0) * clip_duration_);
  }

  void observe(msg::PedestrianState & state) const
  {
    state.id = id_;
    state.pose = gazebo_ros::Convert<geometry_msgs::msg::Pose>(body_->WorldPose());
    state.velocity = gazebo_ros::Convert<geometry_msgs::msg::Vector3>(body_->WorldLinearVel());
  }

private:
  static constexpr double clip_duration_ = 5.791666;
  unsigned int id_;
  ignition::math::Vector3d origin_, size_;
  double radius_, speed_, phase_;
  gazebo::physics::ModelPtr body_;
  gazebo::physics::ActorPtr actor_;
};
}  // namespace s3_pedestrian
