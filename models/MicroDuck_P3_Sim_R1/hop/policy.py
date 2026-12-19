"""P3 simulation only. One finite absolute 15-joint position goal every 20 ms."""

import json
from pathlib import Path

import numpy as np

if __package__:
    from .adapt import READS, features, infer, matrix
else:
    from adapt import READS, features, infer, matrix


def up(q):
    w, x, y, z = q
    return np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])


class Hop:
    period_s = 0.020
    warm_frames = 30
    pulse_frames = 48
    hold_frames = 75
    frames = warm_frames + pulse_frames + hold_frames
    duration_s = frames * period_s
    slew = np.deg2rad(2.4)

    def __init__(self, m, offset=None):
        assert (m.nq, m.nv, m.nu) == (22, 21, 15)
        stand = m.key("stand").id
        self.stand = m.key_ctrl[stand].copy()
        self.ori = up(m.key_qpos[stand, 3:7])
        self.nominal_z = m.key_qpos[stand, 2]
        names = [m.actuator(i).name for i in range(m.nu)]
        self.observer = None
        if offset is None or isinstance(offset, dict):
            p = (
                json.loads(Path(__file__).with_name("weights.json").read_text())
                if offset is None
                else offset
            )
            assert p["names"] == names
            offset = p["offset"]
            if "observer" in p:
                self.observer = p["observer"]
                self.residual = np.asarray(p["x"])[None, :]
                self.upper = np.asarray(p["upper"])
                self.lower = np.asarray(p["lower"])
        self.offset = np.array(offset, float)
        assert self.offset.shape == (self.pulse_frames, m.nu) and np.all(
            np.isfinite(self.offset)
        )
        assert (
            abs(
                np.diff(
                    np.vstack([np.zeros(m.nu), self.offset, np.zeros(m.nu)]), axis=0
                )
            ).max()
            <= self.slew + 1e-10
        )
        self.low, self.high = m.actuator_ctrlrange.T.copy()
        self.frame = self.frames
        self.done = True
        self.skipped = False
        self.prev = self.stand.copy()

    def reset(self, d):
        """Start at the current stand state. Does not mutate or reset the simulator."""
        self.frame = 0
        self.done = False
        self.skipped = False
        self.prev = d.ctrl.copy()
        self.active = self.offset
        self.inputs = []
        self.level = 0.0

    def act(self, d):
        """Returns absolute targets in radians. After completion, continue standing."""
        i = self.frame - self.warm_frames
        if i == 0:
            self.skipped = bool(
                up(d.qpos[3:7]) @ self.ori < np.cos(np.deg2rad(4))
                or abs(d.qpos[2] - self.nominal_z) > 0.012
                or np.linalg.norm(d.qvel[:3]) > 0.06
                or np.linalg.norm(d.qvel[3:6]) > 0.42
                or abs(self.prev - self.stand).max() > 1.0e-6
            )
        # A single correction is inferred causally from angles measured before launch.
        if self.observer is not None and not self.skipped and i in READS:
            self.inputs.extend(features(d.qpos[7:]))
            if i == READS[-1]:
                self.level = infer(self.inputs, self.observer)
                self.active = matrix(
                    self.residual,
                    self.offset,
                    self.level,
                    self.lower,
                    self.upper,
                    self.pulse_frames,
                )[0]
        target = self.stand
        if not self.skipped and 0 <= i < self.pulse_frames:
            target = self.stand + self.active[i]
        self.prev = np.clip(
            self.prev + np.clip(target - self.prev, -self.slew, self.slew),
            self.low,
            self.high,
        )
        self.frame += 1
        self.done = self.frame >= self.frames
        return self.prev.copy()
