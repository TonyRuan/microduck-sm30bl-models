"""Direct policy search for symmetric head/leg trajectories with actuator randomization."""

import json
import sys
import time

import cma
import mujoco as mj
import numpy as np

from domain import DEG, OLD, SPEED, WORK, XML, command_matrix, nominal, set_domain

sys.path.insert(0, str(OLD))
from mujoco.rollout import rollout
from optimize import Engine


def form(domain, e, frames=32):
    import copy

    m = copy.copy(e.m)
    d = set_domain(m, domain)
    mj.mj_step(m, d, nstep=600 + domain["settled"])
    state = np.zeros(mj.mj_stateSize(m, mj.mjtState.mjSTATE_FULLPHYSICS))
    mj.mj_getState(m, d, state, mj.mjtState.mjSTATE_FULLPHYSICS)
    return (
        m,
        d,
        state,
        d.qacc_warmstart.copy(),
        d.subtree_com[1].copy(),
        command_matrix(frames, domain),
        domain,
    )


def assess(t, e, offset):
    m, d, start, warm, com, W, domain = t
    u = e.u + W @ offset
    n = len(u)
    q, s = rollout(m, d, start, u, initial_warmstart=warm)
    act = q[:, :, 8:23]
    vel = q[:, :, 29:44]
    prev = np.concatenate(
        [np.broadcast_to(start[8:23], (n, 1, 15)), act[:, :-1]], axis=1
    )
    oldv = np.concatenate(
        [np.broadcast_to(start[29:44], (n, 1, 15)), vel[:, :-1]], axis=1
    )
    req = (u - prev) * m.actuator_gainprm[:, 0] + oldv * m.actuator_biasprm[:, 2]
    cap = m.actuator_forcerange[0, 1]
    speed = np.abs(vel).max((1, 2))
    drive = (np.abs(oldv) * (req * oldv > 0)).max((1, 2))
    overshoot = np.max(
        np.maximum(act - e.bounds[:, 1], e.bounds[:, 0] - act), axis=(1, 2)
    )
    tilt = np.linalg.norm(s[:, :, 6:9] - e.up, axis=2)
    xy = np.linalg.norm(s[:, :, :2] - com[:2], axis=2) * 1000
    clear = np.min(s[:, :, 11::3], axis=2) * 1000 - 0.25
    events = np.diff(np.pad(clear > 0.01, ((0, 0), (1, 1))).astype(int))
    B, J = np.where(events == 1)
    _, K = np.where(events == -1)
    I = np.minimum(J[:, None] + np.arange(77), u.shape[1] - 1)
    mask = I < K[:, None]
    z = s[:, :, 2]
    rise = np.max((z[B[:, None], I] - z[B, J][:, None]) * 1000 * mask, axis=1)
    gap = np.max(clear[B[:, None], I] * mask, axis=1)
    dur = K - J
    vz = s[:, :, 5]
    score = np.minimum(1.0, dur / 25.0) * (
        np.minimum(1.2, rise)
        + np.minimum(1.2, gap) * 0.94
        + 0.37 * np.minimum(3.0, rise)
        + 0.23 * np.minimum(3.0, gap)
        + 0.28 * np.minimum(1.0, dur / 50.0)
        + 1.8 * vz[B, J]
    )
    rank = np.zeros(n)
    np.maximum.at(rank, B, score)
    peak = np.max(vz * np.clip(clear / 0.1, 0, 1), axis=1)
    sat = np.any(np.abs(req) > cap, axis=2).sum(1)
    rank += np.max(vz, axis=1) * 0.65 + peak * 0.65
    rank -= (
        np.maximum(0.0, speed - min(6.65, domain["rpm"] * SPEED - 0.15)) * 0.95
        + np.maximum(0.0, drive - 4.55) * 0.4
    )
    rank -= (
        np.maximum(0.0, overshoot / DEG + 0.035) * 2.4
        + np.maximum(0.0, tilt.max(1) - 0.112) * 18
        + np.maximum(0.0, tilt[:, -1] - 0.036) * 19
    )
    rank -= (
        np.linalg.norm(s[:, -1, 3:6], axis=1) * 1.15
        + xy.max(1) * 0.007
        + xy[:, -1] * 0.005
    )
    rank -= sat * 0.001 + np.maximum(0.0, np.abs(req).max((1, 2)) - 1.6) * 0.10
    return np.stack(
        [
            rank,
            speed,
            drive,
            clear.max(1),
            np.rad2deg(overshoot),
            np.rad2deg(tilt.max(1)),
            sat,
        ],
        axis=1,
    )


def panel(k):
    a = [
        nominal(),
        nominal(torque=0.90),
        nominal(
            kp=0.96,
            kv=1.1,
            mass=1.015,
            mu=0.65,
            torque=0.93,
            lag=5.0,
            delay=5.0,
            rpm=0.95,
        ),
        nominal(
            interp=True, torque=0.93, kp=1.07, kv=0.92, mass=0.985, mu=0.84, delay=7.0
        ),
    ]
    if k == 1:
        a = [
            nominal(torque=0.9, interp=True),
            nominal(torque=0.9),
            nominal(
                kp=0.9, kv=0.9, mass=1.03, mu=0.60, torque=0.94, lag=3.0, delay=6.0
            ),
            nominal(
                kp=1.1, kv=1.1, mass=0.98, mu=0.87, torque=0.97, interp=False, delay=2.0
            ),
        ]
    return a


def search(name, seed, stage, gens, sigma, start=None):
    WORK.mkdir(exist_ok=True, parents=True)
    e = Engine(XML, 120)
    if start:
        x = np.load(WORK / (start + ".npz"))["x"]
    else:
        x = np.array(json.loads((OLD / "seeds.json").read_text())["120"]["x"])
    es = cma.CMAEvolutionStrategy(x, sigma, dict(popsize=14, seed=seed, verbose=-9))
    env = [form(a, e) for a in panel(stage)]
    t = time.time()
    best = -1e3
    hist = []
    for j in range(gens):
        pop = es.ask()
        if not j:
            pop[0] = x
        offset = e.act(np.array(pop), 32) - e.u
        data = np.stack([assess(m, e, offset) for m in env])
        score = data[:, :, 0].mean(0) * 0.58 + data[:, :, 0].min(0) * 0.42
        es.tell(pop, -score)
        i = score.argmax()
        hist.append([score[i], pop[i], data[:, i]])
        if score[i] > best:
            best = score[i]
            print(
                name,
                j,
                round(time.time() - t, 1),
                round(best, 3),
                data[:, i].round(2).tolist(),
                flush=True,
            )
            np.savez(
                WORK / (name + ".npz"),
                x=pop[i],
                summary=data[:, i],
                offset=e.act(np.array([pop[i]]), 48)[0] - e.u,
            )
        if (j + 1) % 8 == 0 or j == gens - 1:
            np.savez(
                WORK / (name + "_hist.npz"),
                x=np.array([v[1] for v in hist]),
                scores=np.array([v[0] for v in hist]),
                summary=np.array([v[2] for v in hist]),
            )


if __name__ == "__main__":
    search(
        sys.argv[1],
        int(sys.argv[2]),
        int(sys.argv[3]),
        int(sys.argv[4]),
        float(sys.argv[5]),
        sys.argv[6] if len(sys.argv) > 6 else None,
    )
