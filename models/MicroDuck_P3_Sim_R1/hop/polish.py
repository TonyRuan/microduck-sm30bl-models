"""Adversarial panel search over challenging ends of the selected parameter interval."""

import sys
import time

import cma
import numpy as np

from domain import WORK, XML, domains, nominal
from refine import hard, robust_value
from train import Engine, assess, form


def panel3(which):
    p = hard()
    domain = domains(18, 19681)
    high = nominal(torque=0.965, kp=1.08, kv=0.92, mass=0.98, lag=2, mu=0.66, rpm=0.90)
    low = nominal(
        torque=0.91,
        kp=0.925,
        kv=1.05,
        mass=1.021,
        lag=7,
        mu=0.69,
        delay=4,
        rpm=0.91,
        interp=True,
    )
    common = [p[0], p[2], p[3], p[4]]
    if which == 0:
        return common + [domain[1], domain[9]]
    if which == 1:
        return common + [domain[9], nominal(torque=0.853)]
    if which == 2:
        return common + [high, low]
    if which == 3:
        return [
            nominal(),
            nominal(interp=True),
            p[3],
            p[4],
            high,
            low,
            nominal(torque=0.866),
            domain[9],
        ]
    if which == 4:
        return [
            nominal(),
            nominal(interp=True),
            p[3],
            p[4],
            low,
            nominal(torque=0.862, lag=3),
            domain[9],
            domain[1],
        ]
    if which == 6:
        return [
            nominal(),
            nominal(interp=True),
            nominal(torque=0.84),
            nominal(torque=0.84, interp=True),
            p[3],
            p[4],
            domain[9],
        ]
    if which == 5:
        return common + [
            domain[1],
            domain[9],
            low,
            high,
            nominal(torque=0.85),
            nominal(torque=0.90),
            nominal(interp=True),
        ]


def run(name, seed, count, sigma, start, which):
    e = Engine(XML, 120)
    x = np.load(WORK / (start + ".npz"))["x"]
    es = cma.CMAEvolutionStrategy(x, sigma, dict(popsize=13, seed=seed, verbose=-9))
    fixed = [form(a, e, 34) for a in panel3(which)]
    t = time.time()
    hist = []
    best = -1e6
    for j in range(count):
        pop = es.ask()
        if j == 0:
            pop[0] = x
        offset = e.act(np.array(pop), 34) - e.u
        dev = np.stack([assess(m, e, offset) for m in fixed])
        score = robust_value(dev) - 0.25 * np.maximum(0.0, dev[:, :, 1] - 6.78).max(0)
        es.tell(pop, -score)
        i = np.argmax(score)
        hist.append((score[i], pop[i], dev[:, i]))
        if score[i] > best:
            best = score[i]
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
            np.savez(
                WORK / (name + ".npz"),
                x=pop[i],
                summary=dev[:, i],
                offset=e.act(np.array([pop[i]]), 48)[0] - e.u,
            )
        if (j + 1) % 8 == 0 or j == count - 1:
            np.savez(
                WORK / (name + "_hist.npz"),
                x=np.array([v[1] for v in hist]),
                scores=np.array([v[0] for v in hist]),
                summary=np.array([v[2] for v in hist]),
            )


if __name__ == "__main__":
    run(
        sys.argv[1],
        int(sys.argv[2]),
        int(sys.argv[3]),
        float(sys.argv[4]),
        sys.argv[5],
        int(sys.argv[6]),
    )
