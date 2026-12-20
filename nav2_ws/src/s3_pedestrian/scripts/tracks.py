#!/usr/bin/env python3
"""Build observed paths and the GenSafeNav track input from current states only."""

from collections import deque
import json
import math
from pathlib import Path as FilePath

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from s3_pedestrian.msg import PedestrianState
from s3_scene import JACKETS


class TrackHistory:
    def __init__(self):
        self.samples = deque(maxlen=100)
        self.episode = None
        self.last_time = None
        self.finished = False

    def update(self, state):
        stamp = state.header.stamp
        now = (stamp.sec, stamp.nanosec)
        if self.episode != state.episode or now < self.last_time or state.phase == state.READY:
            self.samples.clear()
            self.finished = False
            self.last_time = None
            self.episode = state.episode
        # Keep the complete crossing visible after arrival, until reset or replay.
        if not self.finished and now != self.last_time and state.phase != state.READY:
            self.samples.append(PoseStamped(header=state.header, pose=state.pose))
            self.finished = state.phase == state.FINISHED
        self.last_time = now
        return Path(header=state.header, poses=list(self.samples))


def current_track(state):
    stamp = state.header.stamp
    track = {
        'id': state.id, 'timestamp': stamp.sec + stamp.nanosec * 1e-9,
        'x': state.pose.position.x, 'y': state.pose.position.y,
        'vx': state.velocity.x, 'vy': state.velocity.y, 'radius': state.radius,
    }
    if state.radius <= 0 or not all(math.isfinite(v) for v in track.values()):
        raise ValueError('invalid pedestrian observation')
    return track


def track_message(state, *others):
    """A single predictor input per simulation instant, for all active IDs."""
    stamp = state.header.stamp
    return String(data=json.dumps({
        'header': {'frame_id': state.header.frame_id,
                   'stamp_sec': stamp.sec, 'stamp_nsec': stamp.nanosec},
        'episode': state.episode,
        'tracks': [current_track(s) for s in (state, *others)],
    }, allow_nan=False))


class Observations:
    """The single Gazebo writer emits each frame in order. Never mix frames."""
    def __init__(self, count):
        self.count = count
        self.frame = None
        self.pending = {}

    def add(self, state):
        t = state.header.stamp
        key = (state.episode, state.header.frame_id, t.sec, t.nanosec)
        if key != self.frame:
            self.frame = key
            self.pending.clear()
        if state.id in self.pending:
            return None
        self.pending[state.id] = state
        if len(self.pending) == self.count:
            return [self.pending[i] for i in sorted(self.pending)]
        return None


def robot_markers(folder):
    result = []
    for i, mesh in enumerate(sorted(FilePath(folder).glob('amr_*.stl'))):
        marker = Marker(ns='rect_omni', id=i, type=Marker.MESH_RESOURCE, frame_locked=True)
        marker.header.frame_id = 'base_link'
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 1.0
        marker.mesh_resource = mesh.as_uri()
        rgb = bytes.fromhex(mesh.stem.split('_')[1])
        marker.color.r, marker.color.g, marker.color.b = [c / 255 for c in rgb]
        marker.color.a = 1.0
        result.append(marker)
    return result


def worker_markers(states):
    for s in states:
        body = Marker(header=s.header, ns='worker', id=s.id, type=Marker.CYLINDER)
        body.pose.position.x, body.pose.position.y = s.pose.position.x, s.pose.position.y
        body.pose.position.z = .85
        body.pose.orientation.w = 1.0
        body.scale.x = body.scale.y = 2 * s.radius
        body.scale.z = 1.7
        body.color.r, body.color.g, body.color.b = map(float, JACKETS[s.id-1].split())
        body.color.a = .90
        yield body
        label = Marker(header=s.header, ns='id', id=s.id, type=Marker.TEXT_VIEW_FACING)
        label.pose.position.x, label.pose.position.y = s.pose.position.x, s.pose.position.y
        label.pose.position.z = 1.95
        label.pose.orientation.w = 1.0
        label.scale.z = .32
        label.text = str(s.id)
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        yield label


class Tracks(Node):
    def __init__(self):
        super().__init__('s3_tracks')
        self.histories = {}
        self.paths = {}
        self.observations = Observations(self.declare_parameter('people', 1).value)
        folder = self.declare_parameter('model_folder', '').value
        self.markers = None
        if folder:
            self.robot = robot_markers(folder)
            self.markers = self.create_publisher(MarkerArray, '/s3/markers', 1)
        self.tracks = self.create_publisher(String, '/tracked_objects_json', 10)
        self.create_subscription(PedestrianState, '/s3/pedestrian_state', self.observe, 100)

    def observe(self, state):
        states = self.observations.add(state)
        if not states:
            return
        try:
            message = track_message(*states)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            self.histories.clear()
            for pub in self.paths.values():
                pub.publish(Path(header=state.header))
            return
        self.tracks.publish(message)
        for current in states:
            self.publish_path(current)
        if self.markers and self.markers.get_subscription_count():
            self.markers.publish(MarkerArray(markers=[*self.robot, *worker_markers(states)]))

    def publish_path(self, state):
        if state.id not in self.histories:
            self.histories[state.id] = TrackHistory()
        if state.id not in self.paths:
            self.paths[state.id] = self.create_publisher(Path, f'/s3/history/id_{state.id}', 1)
        self.paths[state.id].publish(self.histories[state.id].update(state))


def main():
    rclpy.init()
    node = Tracks()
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
