"""Out-of-sample comparisons, recorded in SI units unless a column says otherwise."""

import argparse
import csv
import hashlib
import json
import multiprocessing as mp
from collections import Counter
from pathlib import Path

import mujoco as mj
import numpy as np

from assess import Plant, save
from domain import HERE, OLD, P3, XML, domains, nominal

TEST_SEED = 764291
STRESS_SEED = 229463


def cases():
    fixed = dict(
        hold=nominal(),
        linear=nominal(interp=True),
        weak_hold=nominal(torque=0.90),
        weak_linear=nominal(torque=0.90, interp=True),
        lag10=nominal(lag=10),
        linear_lag10=nominal(lag=10, interp=True),
        slow=nominal(rpm=0.90),
        low_friction=nominal(mu=0.55),
        half=nominal(),
        half_linear=nominal(interp=True),
        repeated=nominal(),
        repeated_linear=nominal(interp=True),
        weak84=nominal(torque=0.84),
        weak84_linear=nominal(torque=0.84, interp=True),
        lead_in=nominal(settled=2800),
        mixed_repeat=nominal(settled=400, lag=4, delay=4, torque=0.94, mu=0.68),
    )
    plans = []
    for name, a in fixed.items():
        plans.append(
            dict(
                case=name,
                split="fixed",
                domain=a,
                repeat=3
                if name.startswith("repeated") or name == "mixed_repeat"
                else 1,
                dt=0.0005 if name.startswith("half") else 0.001,
            )
        )
    for i, a in enumerate(domains(64, TEST_SEED)):
        plans.append(
            dict(case=f"holdout_{i:02d}", split="holdout", domain=a, repeat=1, dt=0.001)
        )
    for i, a in enumerate(domains(24, STRESS_SEED)):
        # Independent component variation and noisy encoder reports are not used in training.
        r = np.random.default_rng(STRESS_SEED + i + 2)
        a.update(
            axis=r.uniform(0.98, 1.02, 15).tolist(),
            torque_axis=r.uniform(0.985, 1.015, 15).tolist(),
            body=r.uniform(0.98, 1.02, 16).tolist(),
            damping=r.uniform(0.85, 1.15),
            armature=r.uniform(0.9, 1.1),
            frictionloss=r.uniform(0.75, 1.25),
            tc=r.uniform(0.002, 0.0032),
            noise_deg=0.10,
            noise_seed=int(r.integers(1000000)),
        )
        plans.append(
            dict(case=f"stress_{i:02d}", split="stress", domain=a, repeat=1, dt=0.001)
        )
    return plans


def init():
    global p, old
    p = Plant()
    old = json.loads((OLD / "commands.json").read_text())["120"]


def one(item):
    spec, name, out = item
    trace = (
        out / "raw" / (spec["case"] + ".npz")
        if name == "trained"
        and spec["case"] in ("hold", "linear", "weak_hold", "weak_linear", "repeated")
        else None
    )
    row = p.run(
        spec["domain"],
        old if name == "original" else None,
        trace=trace,
        repeat=spec["repeat"],
        dt=spec["dt"],
    )
    return [dict(model=name, split=spec["split"], case=spec["case"], **k) for k in row]


def stats(rows, key, name):
    cut = [r for r in rows if r["split"] == key and r["model"] == name]
    if not cut:
        return {}
    stats = dict(
        total=len(cut),
        stable=sum(r["stable"] for r in cut),
        success=sum(r["success"] for r in cut),
        failed_reasons=dict(
            Counter(t for r in cut for t in r["reason"].split("+") if t)
        ),
    )
    for k in [
        "rise_mm",
        "clearance_mm",
        "flight_ms",
        "max_rad_s",
        "max_tilt_deg",
        "left_ankle_ms",
        "right_ankle_ms",
        "sat_ms",
        "peak_ground_N",
        "work_J",
    ]:
        stats[k] = dict(
            zip(
                ["min", "p10", "median", "p90", "max"],
                np.percentile([r[k] for r in cut], [0, 10, 50, 90, 100]),
            )
        )
    return stats


def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", choices=[1, 2], type=int, default=1)
    parser.add_argument("--out", type=Path, default=HERE / "recheck")
    parser.add_argument("--fixed", action="store_true")
    args = parser.parse_args()
    out = args.out.resolve()
    (out / "raw").mkdir(parents=True, exist_ok=True)
    specs = cases()
    if args.fixed:
        specs = [e for e in specs if e["split"] == "fixed"]
    save(out / "cases.json", specs)
    meta = dict(
        xml_sha256=digest(XML),
        bounds_sha256=digest(P3 / "bounds.json"),
        weights_sha256=digest(HERE / "weights.json"),
        baseline_sha256=digest(OLD / "commands.json"),
        mujoco=mj.__version__,
        numpy=np.__version__,
        test_seed=TEST_SEED,
        stress_seed=STRESS_SEED,
    )
    rows = []
    with mp.Pool(args.jobs, initializer=init) as pool:
        tasks = [(q, name, out) for q in specs for name in ["trained", "original"]]
        with (out / "episodes.csv").open("w", newline="") as f:
            for z in pool.imap(one, tasks):
                if not rows:
                    writer = csv.DictWriter(f, fieldnames=z[0])
                    writer.writeheader()
                rows.extend(z)
                writer.writerows(z)
                f.flush()
                print(
                    z[0]["case"],
                    z[0]["model"],
                    [
                        (
                            r["reason"] or "ok",
                            round(float(r["rise_mm"]), 2),
                            round(float(r["clearance_mm"]), 2),
                        )
                        for r in z
                    ],
                    flush=True,
                )
    report = dict(meta=meta)
    for group in ["holdout", "stress"]:
        b = {name: stats(rows, group, name) for name in ["original", "trained"]}
        if not b["trained"]:
            continue
        scores = {
            name: {
                r["case"]: r["success"]
                for r in rows
                if r["split"] == group and r["model"] == name
            }
            for name in ["original", "trained"]
        }
        changed = Counter(
            (scores["original"][r], scores["trained"][r]) for r in scores["original"]
        )
        b["paired"] = dict(
            improved=changed[False, True],
            regressed=changed[True, False],
            both_pass=changed[True, True],
            both_fail=changed[False, False],
        )
        report[group] = b
    report["fixed"] = [r for r in rows if r["split"] == "fixed"]
    save(out / "summary.json", report)
    assert meta["weights_sha256"] == digest(HERE / "weights.json")


if __name__ == "__main__":
    main()
