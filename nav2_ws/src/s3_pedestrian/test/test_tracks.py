import json

import pytest

from s3_pedestrian.msg import PedestrianState
from tracks import Observations, TrackHistory, track_message
from s3_scene.warehouse import HEIGHT, RESOLUTION, WIDTH, Warehouse


def sample(t, episode=1, phase=PedestrianState.CROSSING):
    state = PedestrianState(id=1, episode=episode, phase=phase, radius=0.25)
    state.header.frame_id = 'map'
    state.header.stamp.sec = t
    state.header.stamp.nanosec = 125000000
    state.pose.position.x = float(t)
    state.pose.position.y = 1.9
    state.velocity.x = 1.0
    return state


def test_history_reset_and_replay():
    history = TrackHistory()
    history.update(sample(3))
    assert len(history.update(sample(3)).poses) == 1
    assert len(history.update(sample(4, phase=PedestrianState.FINISHED)).poses) == 2
    assert len(history.update(sample(5, phase=PedestrianState.FINISHED)).poses) == 2
    assert not history.update(sample(6, episode=2, phase=PedestrianState.READY)).poses
    assert len(history.update(sample(7, episode=3)).poses) == 1
    assert len(history.update(sample(8, episode=4)).poses) == 1
    assert len(history.update(sample(1, episode=4)).poses) == 1


def test_bounded_and_stamped():
    history = TrackHistory()
    for t in range(120):
        path = history.update(sample(t))
    assert len(path.poses) == 100
    assert path.header == path.poses[-1].header
    assert path.poses[0].header.stamp.sec == 20


def test_current_track_format():
    data = json.loads(track_message(sample(2)).data)
    assert data['header'] == {'frame_id': 'map', 'stamp_sec': 2, 'stamp_nsec': 125000000}
    assert data['tracks'] == [dict(id=1, x=2.0, y=1.9, timestamp=2.125,
                                   vx=1.0, vy=0.0, radius=0.25)]


def test_invalid_observation():
    state = sample(2)
    state.pose.position.y = float('nan')
    with pytest.raises(ValueError):
        track_message(state)


def test_synchronized_tracks():
    group = Observations(2)
    second = sample(1)
    second.id = 2
    assert group.add(second) is None
    assert group.add(second) is None
    first = sample(1)
    current = group.add(first)
    assert current == [first, second]
    assert group.add(first) is None
    data = json.loads(track_message(*current).data)
    assert [t['id'] for t in data['tracks']] == [1, 2]
    assert all(t['timestamp'] == 1.125 for t in data['tracks'])


def test_partial_frames_cannot_cross_time_or_reset():
    group = Observations(2)
    assert group.add(sample(1)) is None
    second = sample(2)
    second.id = 2
    assert group.add(second) is None
    assert group.add(sample(2, episode=2)) is None
    second.episode = 2
    assert group.add(second)[0].episode == 2


def test_static_map_matches_obstacles_and_door(tmp_path):
    warehouse = Warehouse()
    warehouse.write_map(tmp_path)
    data = (tmp_path / 'warehouse.pgm').read_bytes().split(b'\n', 3)[-1]
    assert len(data) == WIDTH * HEIGHT

    def pixel(x, y):
        row = int(HEIGHT/2 - y/RESOLUTION)
        col = int(WIDTH/2 + x/RESOLUTION)
        return data[row*WIDTH + col]

    assert all(pixel(x, y) == 0 for x, y, *_ in warehouse.blocks)
    assert all(pixel(0, y) == 254 for y in range(-9, 10))
    assert pixel(2, 1.2) == 0
    assert pixel(9.6, 1.2) == 254
