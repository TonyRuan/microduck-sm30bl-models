"""Fit a small state observer and optimize gait corrections with paired physical models."""

import sys
import time

import cma
import numpy as np
from mujoco.rollout import rollout

from adapt import READS, features, infer, matrix
from domain import WORK, XML, domains
from polish import panel3
from refine import robust_value
from train import Engine, assess, form


def observe(t, e, base):
    m, d, start, warm, _, W, _ = t
    u = e.u + W[:140] @ base[: W.shape[1]]
    q, _ = rollout(m, d, start, u[None, :, :], initial_warmstart=warm)
    return np.concatenate(
        [features(start[8:23] if j == 0 else q[0, 20 * j - 1, 8:23]) for j in READS]
    )


def fit(e, base):
    x = []
    y = []
    for a in domains(96, 81737) + panel3(5):
        t = form(a, e, 34)
        x.append(observe(t, e, base))
        xy = assess(t, e, base[None, :34])[0]
        y.append(np.clip((2.5 - xy[3]) / 1.75, -1.4, 1.4))
    x = np.array(x)
    y = np.array(y)
    mean = x.mean(0)
    x -= mean
    coef = np.linalg.solve(x.T @ x + np.eye(x.shape[1]) * 1.8, x.T @ (y - y.mean()))
    pred = x @ coef + y.mean()
    print(
        "observer",
        round(np.std(y - pred), 3),
        round(np.std(y), 3),
        round(np.linalg.norm(coef), 3),
        flush=True,
    )
    return dict(mean=mean, coef=coef, bias=y.mean())


def search_adapt(name, seed, ng, scale, start, which, prev=None):
    e = Engine(XML, 120)
    base = np.load(WORK / (start + ".npz"))["offset"]
    observer = fit(e, base)
    fixed = [form(a, e, 34) for a in panel3(which)]
    levels = [infer(observe(t, e, base), observer) for t in fixed]
    print("levels", np.round(levels, 2), flush=True)
    x = np.zeros(96) if not prev else np.load(WORK / (prev + ".npz"))["x"]
    es = cma.CMAEvolutionStrategy(x, scale, dict(popsize=13, seed=seed, verbose=-9))
    t0 = time.time()
    hist = []
    best = -1e6
    for j in range(ng):
        pop = es.ask()
        if j == 0:
            pop[0] = x

        def estimate(item):
            f, v = item
            offset = matrix(np.array(pop), base, v, e.low, e.high, 34)
            return assess(f, e, offset)

        dev = np.stack([estimate(item) for item in zip(fixed, levels)])
        score = robust_value(dev) - 0.20 * np.maximum(0.0, dev[:, :, 1] - 6.78).max(0)
        es.tell(pop, -score)
        i = np.argmax(score)
        hist.append((score[i], pop[i], dev[:, i]))
        if score[i] > best:
            best = score[i]
            print(
                name,
                j,
                round(time.time() - t0, 1),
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
                offset=base,
                **observer,
            )
        if (j + 1) % 8 == 0 or j == ng - 1:
            np.savez(
                WORK / (name + "_hist.npz"),
                x=np.array([v[1] for v in hist]),
                scores=np.array([v[0] for v in hist]),
                summary=np.array([v[2] for v in hist]),
            )


if __name__ == "__main__":
    search_adapt(
        sys.argv[1],
        int(sys.argv[2]),
        int(sys.argv[3]),
        float(sys.argv[4]),
        sys.argv[5],
        int(sys.argv[6]),
        sys.argv[7] if len(sys.argv) > 7 else None,
    )
