"""Use only timestamped S3 observations. Never read a simulator route or future state."""

from collections import deque
import json
from math import hypot, isfinite

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
import numpy as np
from std_msgs.msg import Header

from s4_prediction.msg import PedestrianPrediction, PredictionFrame, PredictionStep


NS = 1_000_000_000
# GenSafeNav/crowd_nav/configs/config.py data.pred_timestep, five in / five out.
PERIOD = 250_000_000
OFFSETS = tuple(i * PERIOD for i in range(1, 6))
MAX_GAP = 150_000_000  # S3 normally delivers a full frame every 100 ms.


def stamp_ns(header):
    return header.stamp.sec * NS + header.stamp.nanosec


def parse_frame(raw):
    frame = json.loads(raw)
    h, episode, tracks = frame['header'], frame['episode'], frame['tracks']
    header = Header(frame_id=h['frame_id'])
    sec, nsec = h['stamp_sec'], h['stamp_nsec']
    if not all(type(i) is int for i in (episode, sec, nsec)) or not (
            0 <= sec < 2**31 and 0 <= nsec < NS and 0 <= episode < 2**64):
        raise ValueError('invalid simulation time or episode')
    header.stamp.sec, header.stamp.nanosec = sec, nsec
    if not isinstance(tracks, list):
        raise ValueError('tracks must be an array')
    observed = {}
    for track in tracks:
        key = track['id']
        if type(key) is not int or not 0 <= key < 2**32 or key in observed:
            raise ValueError('duplicate or invalid ID')
        fields = ('x', 'y', 'vx', 'vy', 'radius', 'timestamp')
        if not all(type(track[k]) in (int, float) and isfinite(track[k]) for k in fields):
            raise ValueError('invalid track values')
        if track['radius'] <= 0 or abs(track['timestamp'] - stamp_ns(header)/NS) > 1e-6:
            raise ValueError('invalid body radius or mixed timestamps')
        observed[key] = track
    return header, episode, observed


def interpolate(a, b, when):
    # Both observations have arrived, and bracket the requested time.
    f = (when - a[0]) / (b[0] - a[0])
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]))


def cv(track):
    return [(track['x'] + track['vx'] * dt/NS, track['y'] + track['vy'] * dt/NS)
            for dt in OFFSETS]


class History:
    def __init__(self):
        self.positions = deque(maxlen=100)
        self.method = None
        self.pending = deque()
        self.estimators = []
        self.counts = []

    def append(self, t, track):
        self.positions.append((t, track['x'], track['y']))
        while len(self.positions) > 2 and self.positions[1][0] <= t - 4*PERIOD:
            self.positions.popleft()

    def window(self):
        t = self.positions[-1][0]
        if self.positions[0][0] > t - 4*PERIOD:
            return None
        i, result = 1, []
        for when in range(t - 4*PERIOD, t+1, PERIOD):
            while self.positions[i][0] < when:
                i += 1
            result.append(interpolate(self.positions[i-1], self.positions[i], when))
        return result

    def calibrate(self, method, centers, factory):
        if method != self.method:
            # A CV warm-up residual must never adjust the GST uncertainty.
            self.method = method
            self.pending.clear()
            self.counts = [0] * len(OFFSETS)
            self.estimators = [factory(i) for i in range(len(OFFSETS))]
        now = self.positions[-1][0]
        # Predictions from DIFFERENT origins can mature in the same input interval.
        # Score each (origin, offset) once and only in its own estimator.
        for i, dt in enumerate(OFFSETS):
            for origin, old, issued in self.pending:
                due = origin + dt
                if due > now:
                    break
                if self.positions[-2][0] < due:
                    x, y = interpolate(self.positions[-2], self.positions[-1], due)
                    error = hypot(x-old[i][0], y-old[i][1])
                    # DtACI also logs coverage. Pair it with the radius actually issued.
                    self.estimators[i].last_prediction = issued[i]
                    self.estimators[i].update_true_value(error)
                    self.counts[i] += 1
        while self.pending and self.pending[0][0] + OFFSETS[-1] <= now:
            self.pending.popleft()
        radii = [float(est.make_prediction()) for est in self.estimators]
        if not all(isfinite(r) for r in radii):
            raise ValueError('invalid uncertainty')
        radii = [max(0., r) for r in radii]
        self.pending.append((now, centers, radii))
        return radii


class Forecast:
    def __init__(self, factory, gst=None):
        self.factory, self.gst = factory, gst
        self.clear()

    def clear(self):
        self.history = {}
        self.missing = set()
        self.last = self.episode = None

    def predict(self, header, episode, tracks):
        now = stamp_ns(header)
        if episode != self.episode or now < self.last or now - self.last > MAX_GAP:
            self.clear()
        elif now == self.last:
            return None
        self.last, self.episode = now, episode
        result = PredictionFrame(header=header, episode=episode)
        if not tracks:
            self.history.clear()
            self.missing.clear()
            result.status = PredictionFrame.EMPTY
            return result
        for key in self.history.keys() - tracks.keys():
            self.missing.add(key)
            del self.history[key]
        self.missing.difference_update(tracks)
        if self.missing:
            result.status = PredictionFrame.TRACK_LOST
            result.missing_ids = sorted(self.missing)

        windows = {}
        for key in sorted(tracks):
            if key not in self.history:
                self.history[key] = History()
            state = self.history[key]
            state.append(now, tracks[key])
            if self.gst:
                window = state.window()
                if window is not None:
                    windows[key] = window
        proposed = self.gst(windows) if windows else {}
        for key, track in sorted(tracks.items()):
            if key in windows:
                method, centers = 'gst', proposed[key]
            else:
                method, centers = 'cv_warmup' if self.gst else 'cv', cv(track)
            if np.shape(centers) != (5, 2) or not np.isfinite(centers).all():
                raise ValueError('invalid model output')
            state = self.history[key]
            radii = state.calibrate(method, centers, self.factory)
            steps = []
            for dt, center, radius, n in zip(OFFSETS, centers, radii, state.counts):
                steps.append(PredictionStep(
                    time_from_start=Duration(sec=dt//NS, nanosec=dt % NS),
                    center=Point(x=float(center[0]), y=float(center[1])),
                    error_radius=radius, calibration_count=n))
            result.predictions.append(PedestrianPrediction(
                id=key, body_radius=float(track['radius']), method=method,
                position=Point(x=float(track['x']), y=float(track['y'])), steps=steps))
        return result
