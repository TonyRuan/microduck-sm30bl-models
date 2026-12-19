"""Causal joint-angle feedback shared between policy search and simulation."""

import numpy as np

DEG = np.pi / 180.0
READS = (0, 3, 7)


def features(q):
    """Signed mean left/right leg flexion and two head joint angles in degrees."""
    return np.r_[0.5 * (q[1:5] - q[11:15]), q[5:7]] / DEG


def infer(x, observer):
    return float(
        np.clip(
            (np.asarray(x) - observer["mean"]) @ observer["coef"] + observer["bias"],
            -1.0,
            1.0,
        )
    )


def matrix(params, base, level, low, high, n):
    """Generate a slew-limited pulse with one bounded, sensor-derived correction."""
    pop = len(params)
    knot_x = np.array([7, 9, 11, 12, 13, 15, 18, 24, 31])
    z = params.reshape(pop, 2, len(knot_x) - 1, 6)
    c = np.zeros((pop, len(knot_x), 6))
    c[:, :-1] = z[:, 0] + level * z[:, 1]
    t = np.arange(7, 32)
    idx = np.minimum(np.searchsorted(knot_x, t, side="right"), len(knot_x) - 1)
    a = ((t - knot_x[idx - 1]) / (knot_x[idx] - knot_x[idx - 1]))[None, :, None]
    residual = (
        (c[:, idx - 1] * (1.0 - a) + c[:, idx] * a)
        * np.array([0.45, 1.1, 1.55, 1.6, 1.8, 1.5])
        * DEG
    )
    seq = np.broadcast_to(base[:n], (pop, n, 15)).copy()
    seq[:, 7:32, 1:7] += residual
    seq[:, 7:32, 11:15] -= residual[:, :, :4]
    seq = np.clip(seq, low, high)
    for i in range(7, n):
        prev = seq[:, i - 1]
        seq[:, i] = prev + np.clip(seq[:, i] - prev, -2.4 * DEG, 2.4 * DEG)
    return seq
