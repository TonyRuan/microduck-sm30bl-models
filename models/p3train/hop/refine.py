"""Robust random-domain training, periodically re-ranked on a fixed development set."""

import sys
import time

import cma
import numpy as np

from domain import WORK, XML, domains, nominal
from train import Engine, assess, form


def hard():
    return [
        nominal(),
        nominal(torque=0.9),
        nominal(torque=0.9, interp=True),
        nominal(
            torque=0.92,
            kp=0.93,
            kv=1.07,
            mass=1.022,
            lag=8,
            mu=0.63,
            delay=7,
            rpm=0.92,
            interp=True,
        ),
        nominal(
            torque=0.98, kp=1.09, kv=0.92, mass=0.98, lag=3, mu=0.83, delay=5, rpm=0.90
        ),
        nominal(
            torque=0.94, kp=0.97, kv=1.1, mass=1.03, lag=4, mu=0.60, delay=8, rpm=0.95
        ),
    ]


def robust_value(z):
    # Risk-adjusted return. We include speed, drive region & end attitude in every environment.
    v = z[:, :, 0]
    c = z[:, :, 3]
    v = v - 0.30 * np.maximum(0.0, 1.32 - c) - 0.50 * np.maximum(0.0, z[:, :, 1] - 6.6)
    return (
        v.mean(0) * 0.40
        + np.sort(v, axis=0)[: max(1, len(v) // 3)].mean(0) * 0.35
        + v.min(0) * 0.25
    )


def run(name, seed, generations, scale, start, choice=0):
    e = Engine(XML, 120)
    x = np.load(WORK / (start + ".npz"))["x"]
    es = cma.CMAEvolutionStrategy(x, scale, dict(popsize=14, seed=seed, verbose=-9))
    fixed = [form(a, e, 34) for a in hard()]
    rngs = domains(generations * 2, seed + 10000)
    bank = [form(a, e, 34) for a in domains(14, 19681)] + fixed
    t = time.time()
    hist = []
    best = -1e6
    archive = [x]
    for j in range(generations):
        pop = es.ask()
        if j == 0:
            pop[0] = x
        offset = e.act(np.array(pop), 34) - e.u
        idx = [0, 3, 4] if not choice else [1, 2, 5]
        env = [fixed[k] for k in idx] + [
            form(a, e, 34) for a in rngs[2 * j : 2 * j + 2]
        ]
        arr = np.stack([assess(m, e, offset) for m in env])
        score = robust_value(arr)
        es.tell(pop, -score)
        archive.append(pop[np.argmax(score)])
        if (j + 1) % 8 == 0 or j == generations - 1:
            archive.append(es.result.xfavorite.copy())
            candidate = np.array(archive)
            test = e.act(candidate, 34) - e.u
            dev = np.stack([assess(m, e, test) for m in bank])
            score = robust_value(dev)
            i = score.argmax()
            print(
                name,
                j,
                round(time.time() - t, 1),
                round(score[i], 3),
                dev[:, i, 3].round(2).tolist(),
                round(dev[:, i, 1].max(), 2),
                round(dev[:, i, 4].max(), 3),
                flush=True,
            )
            hist.append((score[i], candidate[i], dev[:, i]))
            if score[i] > best:
                best = score[i]
                np.savez(
                    WORK / (name + ".npz"),
                    x=candidate[i],
                    summary=dev[:, i],
                    offset=e.act(candidate[i : i + 1], 48)[0] - e.u,
                )
            np.savez(
                WORK / (name + "_hist.npz"),
                x=np.array([v[1] for v in hist]),
                scores=np.array([v[0] for v in hist]),
                summary=np.array([v[2] for v in hist]),
            )
            archive = []


if __name__ == "__main__":
    run(
        sys.argv[1],
        int(sys.argv[2]),
        int(sys.argv[3]),
        float(sys.argv[4]),
        sys.argv[5],
        int(sys.argv[6]),
    )
