"""Replay failed trained cases with frozen weights to identify which joint bound was exceeded."""

import argparse
import csv
import hashlib
import json
import tempfile
from pathlib import Path

import numpy as np

from assess import Plant
from domain import DEG, HERE


def replay(root):
    specs = {a["case"]: a for a in json.loads((root / "cases.json").read_text())}
    meta = json.loads((root / "summary.json").read_text())["meta"]
    assert (
        meta["weights_sha256"]
        == hashlib.sha256((HERE / "weights.json").read_bytes()).hexdigest()
    )
    with (root / "episodes.csv").open() as f:
        records = list(csv.DictReader(f))
    plant = Plant()
    global_rows = []
    with tempfile.TemporaryDirectory(dir=root) as folder:
        trace = Path(folder) / "failed.npz"
        for r in records:
            if r["model"] != "trained" or r["success"] == "True":
                continue
            spec = specs[r["case"]]
            p = plant.run(
                spec["domain"], trace=trace, repeat=spec["repeat"], dt=spec["dt"]
            )[int(r["rep"]) - 1]
            assert p["reason"] == r["reason"]
            with np.load(trace) as d:
                t = d["t"]
                tau = d["torque"]
                v = d["qvel"][:, 6:]
                q = d["qpos"][:, 7:]
                loads = d["loads"].sum(1)
            excess = np.maximum(q - plant.bounds[:, 1], plant.bounds[:, 0] - q) / DEG
            a, b = np.unravel_index(np.argmax(excess), excess.shape)
            j, k = np.unravel_index(np.argmax(abs(v)), v.shape)
            info = dict(
                case=r["case"],
                reason=r["reason"],
                speed_joint=plant.names[k],
                time_s=t[j],
                max_rad_s=abs(v[j, k]),
                omega0=p["omega0"],
                positive_power_peak_rad_s=p["max_drive_rad_s"],
                power_at_peak_W=v[j, k] * tau[j, k],
                ground_at_peak_N=loads[j],
                angle_joint=plant.names[b],
                angle_time_s=t[a],
                angle_deg=q[a, b] / DEG,
                angle_excess_deg=max(0.0, excess[a, b]),
                speed_excess_ms=(abs(v) > p["omega0"]).any(1).sum() * 1000 * spec["dt"],
                angle_excess_ms=(excess > 0).any(1).sum() * 1000 * spec["dt"],
            )
            global_rows.append(info)
            print(
                info["case"],
                info["reason"],
                info["speed_joint"],
                round(info["power_at_peak_W"], 2),
                info["angle_joint"],
                round(info["angle_excess_deg"], 3),
                flush=True,
            )
    if global_rows:
        with (root / "failures.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=global_rows[0])
            writer.writeheader()
            writer.writerows(global_rows)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, default=HERE / "recheck")
    replay(p.parse_args().source)
