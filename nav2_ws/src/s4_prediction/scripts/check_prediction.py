#!/usr/bin/env python3
"""Cross-check S4 outputs against S3 observations and RViz markers in simulation."""

from argparse import ArgumentParser
import json
from math import hypot, isfinite
from time import monotonic

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from s4_prediction.msg import PredictionFrame as Frame


def ns(t):
    return t.sec * 1_000_000_000 + t.nanosec


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def verify(frames, inputs, visuals, args):
    first = frames[0]
    tracks = 0
    checked_layers = 0
    for j, f in enumerate(frames):
        stamp = ns(f.header.stamp)
        require(f.status == Frame.OK and f.episode == first.episode and
                stamp == ns(first.header.stamp) + j*100_000_000, 'Discontinuous prediction')
        observed = inputs[stamp]
        require(observed['episode'] == f.episode and
                observed['header']['frame_id'] == f.header.frame_id == 'map', 'Stamp/frame error')
        people = {t['id']: t for t in observed['tracks']}
        require(sorted(people) == [p.id for p in f.predictions] and
                len(people) == args.people, 'ID mismatch')
        for p in f.predictions:
            track = people[p.id]
            require((p.position.x, p.position.y, p.body_radius) ==
                    (track['x'], track['y'], track['radius']), 'Position/body mismatch')
            warm = args.mode == 'gst' and args.restart and j < 10
            require(p.method == ('cv_warmup' if warm else args.mode), f'Wrong method {p.method}')
            for i, s in enumerate(p.steps, 1):
                offset = 250_000_000*i
                require(ns(s.time_from_start) == offset and s.error_radius >= 0 and
                        all(isfinite(v) for v in (s.center.x, s.center.y, s.error_radius)),
                        'Invalid step')
                if p.method != 'gst':
                    require(abs(s.center.x - track['x'] - track['vx']*i*.25) < 1e-7 and
                            abs(s.center.y - track['y'] - track['vy']*i*.25) < 1e-7, 'CV error')
                if args.restart:
                    age = j-10 if p.method == 'gst' else j
                    require(s.calibration_count == max(0, 1+(age*100-250*i)//100),
                            f'Wrong calibration time at step {i}, frame {j}')
                elif j >= 15:
                    baseline = frames[14].predictions
                    prev = next(a for a in baseline if a.id == p.id)
                    require(s.calibration_count == prev.steps[i-1].calibration_count+j-14,
                            'Mature observation missing or double counted')
            tracks += 1
        if stamp in visuals:
            msg = visuals[stamp]
            layers = {m.ns: m for m in msg.markers if m.type == Marker.SPHERE_LIST}
            expected = [args.show_step] if args.show_step else range(1, 6)
            require(len(layers) == len(expected), 'Unexpected RViz layer count')
            for i in expected:
                layer = layers[f'+{i*.25:.2f} s']
                require(layer.header == f.header and len(layer.points) == args.people,
                        'RViz header or number of centers invalid')
                for dot, p in zip(layer.points, f.predictions):
                    s = p.steps[i-1]
                    require((dot.x, dot.y) == (s.center.x, s.center.y), 'Incorrect marker center')
                checked_layers += 1
            for m in msg.markers:
                if m.type == Marker.CYLINDER:
                    i = round(float(m.ns.split()[0])*4)
                    s = f.predictions[m.id-2].steps[i-1]
                    require(m.scale.x == m.scale.y == 2*s.error_radius, 'Wrong error disc')
    require(checked_layers, 'No matching visualizations')
    require(all(s.calibration_count > 0 for p in frames[-1].predictions for s in p.steps),
            'Some horizons have no feedback')
    print(f'PASS {args.mode} + DtACI, episode {first.episode}, {len(frames)} frames, '
          f'{tracks} tracks, {tracks*5} steps, {checked_layers} RViz layers')
    print('Final calibration counts for first ID:',
          [s.calibration_count for s in frames[-1].predictions[0].steps])
    # Independent retrospective check. Exclude warm-up and forecasts without feedback.
    for i in range(5):
        left, remainder = divmod(250*(i+1), 100)
        errors, hits = [], 0
        for j, f in enumerate(frames):
            if j + left + int(bool(remainder)) >= len(frames):
                break
            a = frames[j+left].predictions
            b = frames[j+left+int(bool(remainder))].predictions
            for p, lo, hi in zip(f.predictions, a, b):
                if p.method != args.mode:
                    continue
                x = lo.position.x + remainder/100*(hi.position.x-lo.position.x)
                y = lo.position.y + remainder/100*(hi.position.y-lo.position.y)
                s = p.steps[i]
                d = hypot(s.center.x-x, s.center.y-y)
                errors.append(d)
                hits += d <= s.error_radius + 1e-9
        print(f'+{(i+1)*.25:.2f}s N={len(errors)} mean error={sum(errors)/len(errors):.3f}m '
              f'empirical coverage={hits/len(errors):.1%}')


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['gst', 'cv'], default='gst')
    parser.add_argument('--people', type=int, default=10)
    parser.add_argument('--show-step', type=int, default=0, choices=range(6))
    parser.add_argument('--restart', action='store_true', help='Call /s3/start before testing')
    parser.add_argument('--frames', type=int, default=36)
    args = parser.parse_args()
    if args.frames < 36:
        parser.error('At least 36 frames are required')
    rclpy.init()
    node = rclpy.create_node('check_s4')
    inputs, frames, visuals = {}, [], {}

    def observe(msg):
        data = json.loads(msg.data)
        h = data['header']
        inputs[h['stamp_sec']*1_000_000_000 + h['stamp_nsec']] = data

    def display(msg):
        if msg.markers:
            visuals[ns(msg.markers[0].header.stamp)] = msg

    def wait(condition):
        end = monotonic() + 35 + .25*args.frames
        while not condition():
            require(monotonic() < end, 'Timeout. Check S3, mode, predictor logs and /clock.')
            rclpy.spin_once(node, timeout_sec=.2)

    try:
        node.create_subscription(String, '/tracked_objects_json', observe, 30)
        node.create_subscription(Frame, '/s4/predictions', frames.append, 30)
        node.create_subscription(MarkerArray, '/s4/markers', display, 5)
        wait(lambda: len(frames) >= 3 and inputs and visuals and frames[-1].status == Frame.OK
             and all(p.method == args.mode for p in frames[-1].predictions))
        if args.restart:
            ep = frames[-1].episode
            start = node.create_client(Trigger, '/s3/start')
            require(start.wait_for_service(timeout_sec=5.), 'No S3 start service')
            request = start.call_async(Trigger.Request())
            wait(request.done)
            require(request.result().success, 'Start rejected')
            wait(lambda: frames[-1].episode != ep)
            frames[:] = [f for f in frames if f.episode != ep]
        else:
            frames.clear()
        wait(lambda: len(frames) > args.frames and
             ns(frames[args.frames-1].header.stamp) in inputs)
        verify(frames[:args.frames], inputs, visuals, args)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
