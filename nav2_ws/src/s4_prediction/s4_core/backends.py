"""Local GenSafeNav-ROS2 adapters. No dependency on its Decider or ROS node."""

from collections import deque
from pathlib import Path
import sys

import numpy as np


def predictor_root():
    # Support source, symlink install and standard isolated/merged colcon installs.
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'gensafe_ws/src/GenSafeNav-ROS2/predictor'
        if (candidate / 'predictor/dt_aci.py').is_file():
            return str(candidate)
    return ''


def _add_predictor(root):
    if not (Path(root) / 'predictor/dt_aci.py').is_file():
        raise FileNotFoundError('Set predictor_root to the GenSafeNav-ROS2 predictor directory')
    path = str(Path(root).resolve())
    if sys.path[0] != path:
        sys.path.insert(0, path)


def dtaci_factory(root, alpha):
    if not 0. < alpha < 1.:
        raise ValueError('alpha must be in (0, 1)')
    _add_predictor(root)
    from predictor.dt_aci import DtACI

    def estimator(index):
        obj = DtACI(alpha=alpha, initial_pred=(index+1)/10)
        # Original diagnostic lists are append-only. Keep live simulation memory bounded.
        for field in ('true_values', 'predictions', 'errors', 'gamma_sequence',
                      'weighted_average_prediction_sequence', 'coverage'):
            setattr(obj, field, deque(maxlen=100))
        return obj

    return estimator


def gst_inputs(windows):
    # Match GenSafeNav-ROS2 Predictor.reset() and Human's default position. In
    # this checkpoint the output changes if the masked slots are removed.
    capacity = 50
    if len(windows) > capacity:
        raise ValueError('GST supports at most 50 simultaneous tracks')
    slots = {key: key for key in windows if 0 <= key < capacity}
    free = iter(sorted(set(range(capacity)) - set(slots.values())))
    for key in sorted(windows.keys() - slots.keys()):
        slots[key] = next(free)
    x = np.full((1, capacity, 5, 2), 15., dtype=np.float32)
    mask = np.zeros((1, capacity, 5, 1), dtype=np.float32)
    for key, slot in slots.items():
        x[0, slot] = windows[key]
        mask[0, slot] = 1.
    return x, mask, slots


class GST:
    """Run the existing checkpoint once per frame for all IDs with full histories."""

    def __init__(self, root):
        import pickle

        import torch

        _add_predictor(root)
        from gst_updated.scripts.wrapper.crowd_nav_interface_parallel import (
            CrowdNavPredInterfaceMultiEnv,
        )

        folder = Path(root) / 'model_weight'
        with (folder / 'checkpoint/args.pickle').open('rb') as stream:
            config = pickle.load(stream)
        if (config.obs_seq_len, config.pred_seq_len) != (5, 5):
            raise ValueError('Expected GenSafeNav 5-in, 5-out GST checkpoint')
        torch.set_num_threads(1)
        torch.manual_seed(config.random_seed)
        self.torch = torch
        self.model = CrowdNavPredInterfaceMultiEnv(
            load_path=str(folder), device=torch.device('cpu'), config=config, num_env=1)

    def __call__(self, windows):
        x, mask, slots = gst_inputs(windows)
        output, valid = self.model.forward(
            self.torch.from_numpy(x), self.torch.from_numpy(mask), sampling=False)
        rows = list(slots.values())
        if not valid[0, rows].all().item():
            raise ValueError('GST rejected a complete observation window')
        centers = output[0, rows, :, :2].detach().cpu().tolist()
        return dict(zip(slots, centers))
