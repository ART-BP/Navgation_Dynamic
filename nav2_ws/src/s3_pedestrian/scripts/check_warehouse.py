#!/usr/bin/env python3
"""Observe a complete circuit without starting, moving or resetting any model."""

from argparse import ArgumentParser
from itertools import combinations
import json
from math import atan2, hypot
from time import monotonic

from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from s3_scene.warehouse import HEIGHT, RESOLUTION, WIDTH, Warehouse
from s3_scene.workers import ROUTES, duration


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def verify(frames, scans, paths, count):
    blocks = Warehouse().blocks
    clearance, gap = float('inf'), float('inf')
    visible = set()
    previous = {}
    samples = {}
    for data in frames:
        tracks = data['tracks']
        require(data['episode'] == frames[0]['episode'], 'Unexpected restart')
        header = data['header']
        t = header['stamp_sec'] + header['stamp_nsec'] * 1e-9
        require(header['frame_id'] == 'map' and
                [s['id'] for s in tracks] == list(range(1, count+1)), 'Invalid frame or IDs')
        samples[round(t, 6)] = tracks
        for s in tracks:
            i, x, y = s['id'], s['x'], s['y']
            speed = abs(ROUTES[i-1][5])
            require(t == s['timestamp'] and abs(hypot(s['vx'], s['vy']) - speed) < .001,
                    f'Invalid observation for ID {i}')
            if i in previous:
                p = previous[i]
                dt = t - p['timestamp']
                moved = hypot(x - p['x'], y - p['y'])
                require(abs(dt - .1) < .002 and abs(moved - speed*dt) < .003,
                        f'ID {i} discontinuity at {t:.3f}: dt={dt:.3f}, motion={moved:.3f}')
            previous[i] = s
            for u, v, w, d, _ in blocks:
                clearance = min(clearance, hypot(max(0, abs(x-u) - w/2),
                                                 max(0, abs(y-v) - d/2)) - s['radius'])
        for a, b in combinations(tracks, 2):
            gap = min(gap, hypot(a['x']-b['x'], a['y']-b['y']) - a['radius'] - b['radius'])
    require(clearance > 0 and gap > 0, 'Pedestrian overlaps a static obstacle or another person')

    start = min(samples)
    for i, path in paths.items():
        require(len(path.poses) == 100, f'ID {i} missing history')
        for pose in path.poses:
            s = samples[round(stamp(pose.header), 6)][i-1]
            p = pose.pose.position
            require(s['x'] == p.x and s['y'] == p.y, f'ID {i} mixed history')
        dt = duration(ROUTES[i-1])
        a, b = frames[0]['tracks'][i-1], frames[round(dt*10)]['tracks'][i-1]
        require(hypot(a['x']-b['x'], a['y']-b['y']) < .075, f'ID {i} did not return')
    for scan in scans:
        t = stamp(scan.header)
        index = round((t-start)*10)
        if not 0 <= index < len(frames):
            continue
        for s in frames[index]['tracks']:
            # Compare the nearest beam with the body surface at the scan time.
            x = s['x'] + (t-s['timestamp'])*s['vx']
            y = s['y'] + (t-s['timestamp'])*s['vy']
            ray = round((atan2(y, x) - scan.angle_min) / scan.angle_increment)
            if 0 <= ray < len(scan.ranges):
                error = abs(scan.ranges[ray] - (hypot(x, y) - s['radius']))
                if error < .04:
                    visible.add(s['id'])
    require(1 in visible and (count < 2 or 2 in visible), 'Missing central crossing returns')
    print(f'PASS {count} workers, {len(frames)} consecutive frames, '
          f'{max(samples)-start:.1f}s, 100 history points per ID')
    print(f'PASS min clearance to fixed obstacles {clearance:.3f}m, '
          f'between people {gap:.3f}m, laser range matches IDs {sorted(visible)}')


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--people', type=int, choices=range(1, len(ROUTES)+1), default=len(ROUTES))
    parser.add_argument('--nav2', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('check_warehouse')
    frames, scans, paths, maps, cells = [], [], {}, [], []

    def costmap(msg):
        m = msg.metadata
        for i, value in enumerate(msg.data):
            if value != 254:
                continue
            x = (i % m.size_x + .5)*m.resolution + m.origin.position.x
            y = (i // m.size_x + .5)*m.resolution + m.origin.position.y
            if abs(x) < .55 and 1.67 < y < 2.4:
                cells.append(stamp(msg.header))
                return

    try:
        node.create_subscription(String, '/tracked_objects_json',
                                 lambda m: frames.append(json.loads(m.data)), 100)
        node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
        for i in range(1, args.people+1):
            node.create_subscription(Path, f'/s3/history/id_{i}',
                                     lambda m, key=i: paths.update({key: m}), 1)
        if args.nav2:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
            node.create_subscription(Costmap, '/local_costmap/costmap_raw', costmap, 5)
        deadline = monotonic() + 150
        seconds = max(duration(r) for r in ROUTES[:args.people]) + 2
        while (len(frames) < 10*seconds or len(paths) < args.people or not scans or
               (args.nav2 and not maps)):
            require(monotonic() < deadline, 'Timeout. Check warehouse launch and people count.')
            rclpy.spin_once(node, timeout_sec=.2)
        # Wait for a common sample across the independently delivered path and JSON topics.
        while any(stamp(p.header) > frames[-1]['tracks'][0]['timestamp'] for p in paths.values()):
            require(monotonic() < deadline, 'No synchronized history')
            rclpy.spin_once(node, timeout_sec=.2)
        verify(frames, scans, paths, args.people)
        if args.nav2:
            m = maps[-1].info
            require((m.width, m.height) == (WIDTH, HEIGHT) and
                    abs(m.resolution-RESOLUTION) < 1e-6 and cells, 'Map or layer mismatch')
            print(f'PASS warehouse map {WIDTH}x{HEIGHT}, door marked in {len(cells)} costmaps')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
