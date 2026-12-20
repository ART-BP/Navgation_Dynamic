#!/usr/bin/env python3
"""Exercise the stock S3 scene with the robot stationary at the origin."""

import argparse
import json
import math
import time

from nav2_msgs.msg import Costmap
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

from s3_pedestrian.msg import PedestrianState as State


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def crossing_cells(grid):
    """Lethal cells in the otherwise empty crossing strip, using the stock robot pose."""
    m = grid.metadata
    for i, cost in enumerate(grid.data):
        if cost == 254:
            x = (i % m.size_x + 0.5) * m.resolution + m.origin.position.x
            y = (i // m.size_x + 0.5) * m.resolution + m.origin.position.y
            if abs(x) < 2.35 and abs(y - 1.9) < 0.35:
                yield x, y


class Check(Node):
    def __init__(self, nav2):
        super().__init__('check_crossing')
        self.states, self.scans, self.tracks = [], [], []
        self.path = None
        self.nav2 = nav2
        self.maps = []
        if nav2:
            self.create_subscription(Costmap, '/local_costmap/costmap_raw', self.maps.append, 10)
        self.create_subscription(State, '/s3/pedestrian_state', self.states.append, 100)
        self.create_subscription(LaserScan, '/scan', self.scans.append, qos_profile_sensor_data)
        self.create_subscription(String, '/tracked_objects_json',
                                 lambda msg: self.tracks.append(json.loads(msg.data)), 100)
        self.create_subscription(Path, '/s3/history/id_1',
                                 lambda msg: setattr(self, 'path', msg), 10)

    def wait(self, condition, label, timeout=15.0):
        deadline = time.monotonic() + timeout
        while not condition():
            require(time.monotonic() < deadline, f'Timeout waiting for {label}')
            rclpy.spin_once(self, timeout_sec=0.1)

    def command(self, name):
        previous = self.states[-1].episode
        service = Trigger if name.startswith('/s3/') else Empty
        client = self.create_client(service, name)
        require(client.wait_for_service(timeout_sec=5.0), f'Missing service {name}')
        future = client.call_async(service.Request())
        self.wait(future.done, name)
        reply = future.result()
        self.destroy_client(client)
        if service is Trigger:
            require(reply.success, reply.message)
        self.wait(lambda: self.states[-1].episode != previous, f'new episode after {name}')
        return self.states[-1].episode

    def reset(self, name):
        episode = self.command(name)
        self.wait(lambda: not self.path.poses and self.tracks[-1]['episode'] == episode,
                  f'empty history and new observation after {name}')
        state = self.states[-1]
        require(state.phase == State.READY and state.velocity.x == 0.0 and
                abs(state.pose.position.x + 2.0) < 1e-6 and
                abs(self.tracks[-1]['tracks'][0]['x'] + 2.0) < 1e-6, f'{name} left stale data')
        print(f'PASS {name}  episode={episode}  x=-2.0  history=0')

    def crossing(self):
        self.scans.clear()
        self.maps.clear()
        episode = self.command('/s3/start')
        self.wait(lambda: self.states[-1].phase == State.FINISHED, 'end of crossing')
        end = stamp(self.states[-1])
        self.wait(lambda: stamp(self.path) >= end and self.scans and stamp(self.scans[-1]) >= end
                  and self.tracks[-1]['tracks'][0]['timestamp'] >= end, 'final samples')
        states = [s for s in self.states if s.episode == episode and stamp(s) <= end]
        tracks = [d for d in self.tracks if d['episode'] == episode
                  and d['tracks'][0]['timestamp'] <= end]
        path = self.path.poses
        require(len(states) == len(path) == len(tracks) == 41,
                f'Expected 41 samples, got states={len(states)}, path={len(path)}, '
                f'tracks={len(tracks)}')
        start = stamp(states[0])
        for i, (s, p, d) in enumerate(zip(states, path, tracks)):
            t = stamp(s)
            x, y = s.pose.position.x, s.pose.position.y
            speed = 1.0 if i < 40 else 0.0
            require(s.id == 1 and s.header.frame_id == 'map' and s.radius == 0.25 and
                    abs(t - start - i * 0.1) < 0.002 and abs(x - (-2 + t - start)) < 0.002
                    and abs(y - 1.9) < 0.002 and abs(s.velocity.x - speed) < 0.002,
                    f'Unexpected motion or timestamp at sample {i}')
            require(p.header == s.header and p.pose == s.pose, f'Path mismatch at sample {i}')
            track, = d['tracks']
            require(d['header']['frame_id'] == 'map' and track['timestamp'] == t and
                    track['id'] == s.id and track['x'] == x and track['y'] == y,
                    f'JSON mismatch at sample {i}')

        # Independent check against the laser on the original stationary rect_omni.
        errors = []
        for scan in self.scans:
            dt = stamp(scan) - start
            if 0 <= dt < 4.0:
                x = -2.0 + dt
                angle = math.atan2(1.9, x)
                index = round((angle - scan.angle_min) / scan.angle_increment)
                expected = math.hypot(x, 1.9) - 0.25
                errors.append(abs(scan.ranges[index] - expected))
        hits = sum(error < 0.05 for error in errors)
        require(len(errors) >= 35 and hits >= 0.95 * len(errors),
                f'Only {hits}/{len(errors)} laser returns within 5 cm. Check robot origin.')
        if self.nav2:
            require(any(abs(x) < 0.45 for grid in self.maps if start < stamp(grid) < end
                        for x, _ in crossing_cells(grid)), 'Missing pedestrian in local costmap')
        print(f'PASS crossing  episode={episode}  duration={end-start:.3f}s  '
              f'path={len(path)}  JSON={len(tracks)}  laser={hits}/{len(errors)}')
        return [p.pose.position.x for p in path]

    def run(self, gazebo_resets):
        self.wait(lambda: self.states and self.scans and self.tracks and self.path,
                  'state, scan, JSON and history topics')
        if self.nav2:
            self.wait(lambda: self.maps, 'Nav2 local costmap')
        self.reset('/s3/reset')
        first = self.crossing()
        second = self.crossing()
        require(max(abs(a - b) for a, b in zip(first, second)) < 0.002, 'Replay mismatch')
        self.reset('/s3/reset')
        if self.nav2:
            reset_time = stamp(self.states[-1])
            self.wait(lambda: stamp(self.maps[-1]) >= reset_time + 1.0, 'updated costmap')
            cells = list(crossing_cells(self.maps[-1]))
            require(cells and all(math.hypot(x + 2.0, y - 1.9) < 0.35 for x, y in cells),
                    f'Expected only stationary pedestrian at start, found {cells}')
            print('PASS local costmap  marked during crossing, no stale cells after reset')
        if gazebo_resets:
            for name in ('/reset_world', '/reset_simulation'):
                self.command('/s3/start')
                self.wait(lambda: len(self.path.poses) >= 5, 'partial crossing')
                self.reset(name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--nav2', action='store_true',
                        help='Also check marking and clearing in the Nav2 local costmap')
    parser.add_argument('--gazebo-resets', action='store_true',
                        help='Also reset the entire Gazebo world and simulation clock')
    args = parser.parse_args()
    rclpy.init()
    node = Check(args.nav2)
    try:
        node.run(args.gazebo_resets)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
