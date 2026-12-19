"""Model perturbations and timing assumptions for simulated hops only."""

import os
from pathlib import Path

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
WORK = Path(os.environ.get("HOP_TRAIN_OUT", HERE / "training"))
P3 = HERE.parent / "simulation"
OLD = HERE.parent / "jump"
XML = P3 / "balance.xml"
DEG = np.pi / 180.0
RATED = 0.980665
SPEED = 73 * np.pi / 30.0


def nominal(**kw):
    a = dict(
        torque=1.0,
        mu=0.75,
        kp=1.0,
        kv=1.0,
        mass=1.0,
        rpm=1.0,
        lag=0.0,
        delay=0.0,
        interp=False,
        tilt=0.0,
        settled=0,
    )
    a.update(kw)
    return a


def set_domain(m, a):
    m.body_mass[1:] *= a["mass"]
    m.body_inertia[1:] *= a["mass"]
    m.geom_friction[:, 0] = a["mu"]
    m.actuator_gainprm[:, 0] *= a["kp"]
    m.actuator_biasprm[:, 1] *= a["kp"]
    m.actuator_biasprm[:, 2] *= a["kv"]
    m.actuator_forcerange[:] = RATED * a["torque"] * np.array([-1.0, 1.0])
    if "axis" in a:
        scale = np.array(a["body"])
        m.body_mass[1:] *= scale
        m.body_inertia[1:] *= scale[:, None]
        axis = np.array(a["axis"])
        m.actuator_gainprm[:, 0] *= axis
        m.actuator_biasprm[:, 1] *= axis
        m.actuator_biasprm[:, 2] *= axis
        m.actuator_forcerange[:] = (
            np.minimum(1.0, a["torque"] * np.array(a["torque_axis"]))[:, None]
            * RATED
            * np.array([-1.0, 1.0])
        )
        m.dof_damping[6:] *= a["damping"]
        m.dof_armature[6:] *= a["armature"]
        m.dof_frictionloss[6:] *= a["frictionloss"]
        m.geom_solref[[i for i in range(m.ngeom) if "_sole_" in m.geom(i).name], 0] = a[
            "tc"
        ]
    d = mj.MjData(m)
    mj.mj_setConst(m, d)
    mj.mj_resetDataKeyframe(m, d, 0)
    if a["tilt"]:
        mj.mju_quatIntegrate(d.qpos[3:7], np.array([0.0, 1.0, 0.0]), a["tilt"] * DEG)
    mj.mj_forward(m, d)
    return d


def command_matrix(frames, a):
    """Filter from 50 Hz to 1 kHz. Output = reference + W @ (commands-reference)."""
    time = np.arange(frames * 20) - int(round(a["delay"]))
    idx = time // 20
    w = np.zeros((len(time), frames))
    ii = np.arange(len(time))
    good = idx >= 0
    w[ii[good], idx[good]] = 1.0
    if a["interp"]:
        w *= ((time % 20 + 1) / 20)[:, None]
        good = idx >= 1
        w[ii[good], idx[good] - 1] = 1.0 - (time[good] % 20 + 1) / 20
    if a["lag"]:
        b = np.exp(-1.0 / a["lag"])
        w *= 1.0 - b
        for i in range(1, len(w)):
            w[i] += b * w[i - 1]
    return w


def domains(n, seed):
    """Independent stratified grids per column."""
    rng = np.random.default_rng(seed)
    keys = dict(
        torque=(0.90, 1.0),
        mu=(0.55, 0.95),
        kp=(0.9, 1.1),
        kv=(0.9, 1.1),
        mass=(0.97, 1.03),
        rpm=(0.90, 1.1),
        delay=(0.0, 12.0),
        lag=(0.0, 10.0),
    )
    vals = {
        k: a + (b - a) * (rng.random(n) + rng.permutation(n)) / n
        for k, (a, b) in keys.items()
    }
    table = []
    for i in range(n):
        a = nominal(**{k: float(v[i]) for k, v in vals.items()})
        a["delay"] = int(round(a["delay"]))
        a["interp"] = bool(i % 2)
        a["settled"] = int(rng.integers(0, 31)) * 20
        table.append(a)
    return table
