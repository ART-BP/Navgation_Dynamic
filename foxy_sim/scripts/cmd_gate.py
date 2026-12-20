#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class CmdGate(Node):

    def __init__(self):
        super().__init__('gensafe_gate')

        self.declare_parameter('enabled', False)
        self.declare_parameter('goal_x', 2.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_tolerance', 0.3)

        self.last_cmd_time = 0.0
        self.last_odom_time = 0.0

        self.cmd = None
        self.robot_x = None
        self.robot_y = None

        self.max_speed = 0.8
        self.max_wz = 0.8
        self.cmd_timeout = 0.8
        self.odom_timeout = 0.8

        self.pub = self.create_publisher(
            Twist, '/sim/cmd_vel', 10
        )

        self.create_subscription(
            Twist,
            '/gensafe/cmd_vel',
            self.cmd_callback,
            10
        )

        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.create_timer(0.05, self.control)

        self.get_logger().info(
            'GenSafeNav command gate started, enabled=false'
        )

    def cmd_callback(self, msg):
        self.cmd = msg
        self.last_cmd_time = time.monotonic()

    def odom_callback(self, msg):
        self.last_odom_time = time.monotonic()
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def control(self):

        output = Twist()
        now = time.monotonic()

        enabled = self.get_parameter('enabled').value

        if not enabled or self.cmd is None:
            self.pub.publish(output)
            return

        if now - self.last_cmd_time > self.cmd_timeout:
            self.pub.publish(output)
            return

        if now - self.last_odom_time > self.odom_timeout:
            self.pub.publish(output)
            return

        goal_x = float(self.get_parameter('goal_x').value)
        goal_y = float(self.get_parameter('goal_y').value)
        goal_tolerance = float(self.get_parameter('goal_tolerance').value)

        if self.robot_x is not None:
            distance = math.hypot(
                self.robot_x - goal_x,
                self.robot_y - goal_y
            )

            if distance <= goal_tolerance:
                self.pub.publish(output)
                return

        vx = self.cmd.linear.x
        vy = self.cmd.linear.y
        wz = self.cmd.angular.z

        if not all(map(math.isfinite, (vx, vy, wz))):
            self.pub.publish(output)
            return

        speed = math.hypot(vx, vy)

        if speed > self.max_speed:
            scale = self.max_speed / speed
            vx *= scale
            vy *= scale

        output.linear.x = vx
        output.linear.y = vy

        output.angular.z = max(
            -self.max_wz,
            min(self.max_wz, wz)
        )

        self.pub.publish(output)


def main():
    rclpy.init()
    node = CmdGate()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
