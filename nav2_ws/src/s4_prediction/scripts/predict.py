#!/usr/bin/env python3
"""Consume the current S3 frame and publish a time-aligned prediction snapshot."""

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header, String
from visualization_msgs.msg import MarkerArray

from s4_core.backends import dtaci_factory, predictor_root
from s4_core.forecast import Forecast, stamp_ns, parse_frame
from s4_core.markers import markers
from s4_prediction.msg import PredictionFrame as Frame


class Predictor(Node):
    def __init__(self):
        super().__init__('s4_predictor')
        mode = self.declare_parameter('mode', 'cv').value
        alpha = self.declare_parameter('alpha', .1).value
        root = self.declare_parameter('predictor_root', predictor_root()).value
        self.declare_parameter('show_step', 0)
        self.timeout = 350_000_000
        if mode not in ('cv', 'gst'):
            raise ValueError('Expected mode cv or gst')
        factory = dtaci_factory(root, alpha)
        gst = None
        if mode == 'gst':
            from s4_core.backends import GST
            gst = GST(root)
        self.engine = Forecast(factory, gst)
        self.frames = self.create_publisher(Frame, '/s4/predictions', 5)
        self.visuals = self.create_publisher(MarkerArray, '/s4/markers', 1)
        self.last = None
        self.create_subscription(String, '/tracked_objects_json', self.receive, 10)
        self.create_timer(.05, self.watchdog)
        self.get_logger().info(f'{mode} + DtACI ready, alpha={alpha}, 5 steps at 0.25 s')

    def emit(self, frame):
        self.last = frame
        self.frames.publish(frame)
        show = self.get_parameter('show_step').value
        self.visuals.publish(markers(frame, show if 1 <= show <= 5 else 0))

    def invalidate(self, status, header, episode):
        self.engine.clear()
        self.emit(Frame(status=status, header=header, episode=episode))

    def watchdog(self):
        if self.last is None or self.last.status == Frame.STALE:
            return
        age = self.get_clock().now().nanoseconds - stamp_ns(self.last.header)
        if age > self.timeout or age < -self.timeout:
            self.invalidate(Frame.STALE, self.last.header, self.last.episode)

    def receive(self, msg):
        now = self.get_clock().now()
        try:
            header, episode, observed = parse_frame(msg.data)
        except (ValueError, TypeError, KeyError, AssertionError, OverflowError) as exc:
            self.get_logger().error(f'Invalid S3 observation: {exc}')
            self.invalidate(Frame.INVALID_INPUT, Header(frame_id='map', stamp=now.to_msg()), 0)
            return
        if header.frame_id != 'map':
            self.invalidate(Frame.FRAME_ERROR, header, episode)
            return
        if abs(now.nanoseconds - stamp_ns(header)) > self.timeout:
            self.invalidate(Frame.STALE, header, episode)
            return
        try:
            if self.engine.episode != episode:
                np.random.seed(1000)
            result = self.engine.predict(header, episode, observed)
        except (RuntimeError, ArithmeticError, ValueError, KeyError) as exc:
            self.get_logger().error(f'Prediction failed: {exc}')
            self.invalidate(Frame.MODEL_ERROR, header, episode)
            return
        if result is not None:
            self.emit(result)


def main():
    rclpy.init()
    node = Predictor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
