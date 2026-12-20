import json

import pytest

from s4_core.forecast import Forecast, parse_frame
from s4_prediction.msg import PredictionFrame


class Recorder:
    def __init__(self, index):
        self.scores = []

    def make_prediction(self):
        return self.scores[-1] if self.scores else .1

    def update_true_value(self, residual):
        self.scores.append(residual)


def frame(ms, episode=1, ids=(1,), x=None):
    data = dict(header=dict(frame_id='map', stamp_sec=ms//1000, stamp_nsec=(ms % 1000)*10**6),
                episode=episode, tracks=[
                    dict(id=i, x=x if x is not None else ms/1000, y=float(i), vx=1., vy=0.,
                         timestamp=ms/1000, radius=.25) for i in ids])
    return parse_frame(json.dumps(data))


def test_cv_and_maturity():
    engine = Forecast(Recorder)
    for t in range(0, 1500, 100):
        out = engine.predict(*frame(t))
        assert out.status == PredictionFrame.OK
        p, = out.predictions
        assert p.position.x == t/1000 and p.body_radius == .25 and p.method == 'cv'
        for i, step in enumerate(p.steps, 1):
            assert step.center.x == pytest.approx(t/1000 + .25*i)
            dt = step.time_from_start
            assert dt.sec + dt.nanosec*1e-9 == .25*i
            assert step.calibration_count == max(0, 1 + (t-250*i)//100)
    assert engine.predict(*frame(1400)) is None


def test_delayed_residuals_are_specific_to_id_and_horizon():
    engine = Forecast(Recorder)
    for t in range(0, 600, 100):
        h, episode, tracks = frame(t, ids=(2, 1))
        tracks[2]['x'] *= 3.
        engine.predict(h, episode, tracks)
    for key, factor in [(1, 0.), (2, 2.)]:
        estimators = engine.history[key].estimators
        assert estimators[0].scores == pytest.approx([factor*.25]*3)
        assert estimators[1].scores == pytest.approx([factor*.5])
        assert all(not e.scores for e in estimators[2:])


def test_empty_missing_replay_and_backwards_clock():
    engine = Forecast(Recorder)
    for t in range(0, 600, 100):
        engine.predict(*frame(t, ids=(2, 1)))
    out = engine.predict(*frame(600))
    assert out.status == PredictionFrame.TRACK_LOST and list(out.missing_ids) == [2]
    out = engine.predict(*frame(700, ids=(1, 2)))
    assert out.predictions[1].steps[0].calibration_count == 0
    for ms, ep in [(800, 2), (0, 2), (900, 2)]:
        out = engine.predict(*frame(ms, episode=ep))
        assert not any(s.calibration_count for s in out.predictions[0].steps)
        assert len(engine.history[1].positions) == 1
    out = engine.predict(*frame(1000, episode=2, ids=()))
    assert out.status == PredictionFrame.EMPTY and not engine.history


def test_input_validation():
    with pytest.raises(ValueError):
        frame(300, ids=(1, 1))
    with pytest.raises(ValueError):
        frame(200, x=float('nan'))


def test_dtaci_real_and_visualization():
    from rclpy.serialization import deserialize_message, serialize_message
    from visualization_msgs.msg import Marker

    from s4_core.backends import dtaci_factory, predictor_root
    from s4_core.markers import markers
    engine = Forecast(dtaci_factory(predictor_root(), .1))
    for t in range(0, 400, 100):
        out = engine.predict(*frame(t, x=t/100.))
    assert deserialize_message(serialize_message(out), PredictionFrame) == out
    p = out.predictions[0]
    assert p.steps[0].error_radius > .1
    assert [s.error_radius for s in p.steps[1:]] == [.2, .3, .4, .5]
    msg = markers(out)
    discs = [m for m in msg.markers if m.type == Marker.CYLINDER]
    assert len(discs) == 5
    for i, m in enumerate(discs):
        assert m.header == out.header
        assert m.scale.x == m.scale.y == 2*p.steps[i].error_radius
        assert m.pose.position.x == p.steps[i].center.x
    assert {m.ns for m in markers(out, 3).markers[1:]} == {'+0.75 s'}
    assert markers(PredictionFrame()).markers[0].action == Marker.DELETEALL


def test_gst_resampling_and_separate_warmup():
    batches = []

    def gst(windows):
        batches.append(windows)
        return {key: [(0., 0.)]*5 for key in windows}

    engine = Forecast(Recorder, gst)
    for ms in range(0, 1400, 100):
        ids = (1, 2) if ms >= 500 else (1,)
        out = engine.predict(*frame(ms, ids=ids))
        p = out.predictions[0]
        if ms < 1000:
            assert p.method == 'cv_warmup' and not batches
        elif ms == 1000:
            assert batches == [{1: [(j*.25, 1.) for j in range(5)]}]
            assert p.method == 'gst' and all(s.calibration_count == 0 for s in p.steps)
        elif ms == 1300:
            assert p.steps[0].calibration_count == 1
            assert all(s.calibration_count == 0 for s in p.steps[1:])
        if ms >= 500:
            assert out.predictions[1].method == 'cv_warmup'
    out = engine.predict(*frame(1400, episode=2))
    assert out.predictions[0].method == 'cv_warmup'
    assert not any(s.calibration_count for s in out.predictions[0].steps)


def test_invalid_model():
    def gst(windows):
        return {1: [(0., float('nan'))]*5}

    engine = Forecast(Recorder, gst)
    for ms in range(0, 1000, 100):
        engine.predict(*frame(ms))
    with pytest.raises(ValueError):
        engine.predict(*frame(1000))


def test_original_gst_layout_and_mask():
    from s4_core.backends import gst_inputs
    x, mask, slots = gst_inputs({1: [(1., 2.)]*5})
    assert x.shape == (1, 50, 5, 2) and mask.shape == (1, 50, 5, 1)
    assert slots == {1: 1}
    assert (x[0, 1] == (1., 2.)).all() and (x[0, 0] == 15.).all()
    assert mask.sum() == 5 and mask[0, 1].all()
    _, _, slots = gst_inputs({999: [(0., 0.)]*5, 0: [(1., 1.)]*5})
    assert slots == {0: 0, 999: 1}
