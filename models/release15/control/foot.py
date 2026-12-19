"""Replay position commands on a free robot and measure footfalls, motion and clearances."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
SIDES = ("left", "right")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sole_vertices(model, side):
    geom = model.geom("vis_" + side + "_foot").id
    mesh = model.geom_dataid[geom]
    addr, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    return geom, np.asarray(model.mesh_vert[addr:addr + count], dtype=float)


def swing_events(t, xyz, zmin, loads):
    """Include a flight only when unloaded continuously, clearing the whole CAD sole."""
    flights = []
    for side in range(2):
        unloaded = loads[:,side] < 1.
        changes = np.diff(np.r_[False, unloaded, False].astype(int))
        for start, end in zip(np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)):
            if start == 0 or end >= len(t):
                continue
            duration = t[end] - t[start]
            h = zmin[start:end,side].max()
            opposite_loaded = np.mean(loads[start:end,1-side] > 3.)
            forward = xyz[end,side,0] - xyz[start,side,0]
            if duration < .025 or h < .0015 or opposite_loaded < .85:
                continue
            flights.append(dict(side=SIDES[side], lift_s=round(float(t[start]),4),
                land_s=round(float(t[end]),4), duration_s=round(float(duration),4),
                fully_clear_mm=round(float(h*1000),3),
                foot_swing_dx_mm=round(float(forward*1000),3),
                landing_x_m=round(float(xyz[end,side,0]),5),
                leading_relative_other_at_landing_mm=round(float((xyz[end,side,0]-xyz[end,1-side,0])*1000),2),
                other_foot_support_fraction=round(float(opposite_loaded),4)))
    flights.sort(key=lambda row: row["land_s"])
    return flights


