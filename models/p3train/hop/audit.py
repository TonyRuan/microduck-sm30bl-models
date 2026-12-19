"""Read-only integrity checks, including reconstructing 50 Hz goals from the saved states."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from domain import DEG, HERE, OLD, P3, XML
from policy import Hop


def verify(root):
    summary = json.loads((root / "summary.json").read_text())
    for name, file in [
        ("xml", XML),
        ("bounds", P3 / "bounds.json"),
        ("weights", HERE / "weights.json"),
        ("baseline", OLD / "commands.json"),
    ]:
        assert (
            hashlib.sha256(file.read_bytes()).hexdigest()
            == summary["meta"][name + "_sha256"]
        )
    with (root / "episodes.csv").open() as f:
        rows = list(csv.DictReader(f))
    m = mj.MjModel.from_xml_path(str(XML))
    for dest in (root / "raw").glob("*.npz"):
        with np.load(dest, allow_pickle=False) as h:
            N = len(h["t"])
            assert N == Hop.frames * 20 * (3 if dest.stem == "repeated" else 1)
            assert np.max(abs(np.diff(h["t"]) - 0.001)) < 1e-10
            expected = [
                row
                for row in rows
                if row["case"] == dest.stem and row["model"] == "trained"
            ]
            x = SimpleNamespace(qpos=h["qpos"], qvel=h["qvel"], ctrl=h["ctrl"])
            target = h["target"]
            assert np.max(abs(np.diff(target, axis=0))) <= 2.4 * DEG + 1e-9
            p = Hop(m)
            for i in range(0, N, 20):
                d = SimpleNamespace(
                    qpos=x.qpos[i], qvel=x.qvel[i], ctrl=x.ctrl[max(0, i - 1)]
                )
                if not i % (Hop.frames * 20):
                    p.reset(d)
                goal = p.act(d)
                np.testing.assert_allclose(
                    target[i : i + 20],
                    np.broadcast_to(goal, (20, m.nu)),
                    atol=1e-12,
                    rtol=0.0,
                )
                assert p.done == ((i // 20 + 1) % Hop.frames == 0)
            lim = float(expected[0]["limit_max_Nm"])
            assert abs(h["torque"]).max() <= lim + 1e-9
            air = (h["clear"].min(1) > 0) & ~h["contact"]
            z = h["com"][:, 2]
            for r in expected:
                start = round(float(r["start_s"]) * 1000)
                duration = round(float(r["flight_ms"]))
                sel = slice(start, start + duration)
                assert (
                    not air[start - 1] and air[sel].all() and not air[start + duration]
                )
                rise = (z[sel].max() - z[start]) * 1000.0
                gap = h["clear"][sel].min(1).max() * 1000.0
                np.testing.assert_allclose(
                    [rise, gap],
                    [float(r["rise_mm"]), float(r["clearance_mm"])],
                    rtol=0.0,
                    atol=1e-8,
                )
            print(dest.name, N, "frames; controller and flight match")
    for split in ("holdout", "stress"):
        if split not in summary:
            continue
        for name in ["trained", "original"]:
            subset = [r for r in rows if r["model"] == name and r["split"] == split]
            total = summary[split][name]["total"]
            assert len(subset) == len(set(r["case"] for r in subset)) == total
            ok = sum(r["success"] == "True" for r in subset)
            assert ok == summary[split][name]["success"]
            print(split, name, ok, total)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, default=HERE / "results")
    verify(p.parse_args().source)
