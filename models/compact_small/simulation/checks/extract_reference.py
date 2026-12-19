"""Regenerate the bundled test fixture from the 42.3 cm fabrication workspace.

Optional authoring tool; running the model or the portable physics tests only
needs cad_reference.json. Requires the fabrication repo's CAD Python packages.
"""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import trimesh


def read(path):
    return json.loads(path.read_text())


def capture(root):
    compact = root / "compact_small"
    out = compact / "outputs"
    layout = read(out / "frame/placement.json")
    joints = layout["joints"]
    parts = read(out / "assembly/parts.json")
    motion = read(out / "frame/motion-check.json")
    release = read(out / "validation/装配STEP回读.json")
    grav = read(out / "validation/gravity.json")["scenarios"]["A2"]
    standing = next(v for v in grav["planted_feet_lean"] if v["angle_deg"] == 14)
    raw_mesh = {}
    mass_elements = defaultdict(list)
    bodies = {}
    shapes = {}
    soles = {}
    for p in parts:
        filename = p["mesh"]
        if filename not in raw_mesh:
            raw_mesh[filename] = trimesh.load_mesh(root / filename)
        source = raw_mesh[filename]
        X = np.asarray(p["matrix"])
        body = p["motion"] or "torso"
        bounds = trimesh.transform_points(source.vertices, X)
        shapes[p["name"]] = {"body": body, "bounds_mm":np.round([bounds.min(0), bounds.max(0)], 5).tolist()}
        if p["name"] in ("left_foot","right_foot"):
            from scipy.spatial import ConvexHull
            near_floor=bounds[bounds[:,2]<=bounds[:,2].min()+.05,:2]
            soles[p["name"].split("_")[0]]=near_floor[ConvexHull(near_floor).vertices].round(6).tolist()
        part = p["part"].lower()
        center = source.center_mass.copy()
        if part == "ref_sm30bl_shaft":
            continue
        if part == "ref_sm30bl_case":
            grams = 102.
            center = np.array([0., -10., 18.9])
        elif part == "ref_mr105zz":
            grams = 1.15
        elif part == "ref_5x3p2x8_sleeve":
            grams = .246
        else:
            material = p["material"].lower()
            if "alum" in material or "6061" in material:
                density = 2.70
            elif any(s in material for s in ("steel","stainless","metal","碳钢","不锈钢")):
                density = 7.85
            elif "brass" in material:
                density = 8.45
            else:
                density = 1.27
            grams = abs(source.volume) * density / 1000.
        mass_elements[body].append((grams, (X @ np.r_[center,1.])[:3]))
    for name, j in joints.items():
        X = np.asarray(j["matrix"])
        for label, grams, local in (("fixed_motion", 8., [0., -10., 24.]), ("moving_motion", 6., [0., 11., 25.])):
            mass_elements[j[label] or "torso"].append((grams,(X @ np.r_[local,1.])[:3]))
    cargo = read(out / "tray/tray.json")
    mass_elements["torso"].append((250., cargo["cargo_center_mm"]))
    for body, group in mass_elements.items():
        grams = np.array([m for m,c in group])
        centroid = np.average([c for m,c in group],axis=0,weights=grams)
        bodies[body] = {"mass_kg": round(float(grams.sum()/1000),10), "center_mm": centroid.round(7).tolist()}
    assert abs(sum(b["mass_kg"] for b in bodies.values()) - standing["mass_kg"]) < .0001
    sys.path.insert(0,str(compact / "frame"))
    import verify
    from replay import pose_list
    items = verify.items_for(joints)
    component_bodies={it["name"]:it["motion"] or "torso" for it in items}
    checker = verify.Checker(joints,items)
    groups = {}
    for amp, group in pose_list(joints).items():
        rows = []
        for index, pose in enumerate(group):
            pairs = checker.collisions(pose)
            rows.append({"q_deg": [round(v,10) for v in pose.values()], "cad_pairs": pairs})
        assert sum(bool(row["cad_pairs"]) for row in rows) == motion["combined"][amp]["count"]
        groups[amp] = rows
    records = {n: {"parent": j["parent"] or "torso", "center_mm": j["center"], "axis": j["axis"],
               "isolated_deg": [motion["isolated"][n][s]["last_clear_test_deg"] for s in ["-1","1"]]}
               for n,j in joints.items()}
    witnesses = []
    for n,j in motion["isolated"].items():
        for side,r in j.items():
            if r["first_overlap"]:
                witnesses.append({"joint":n, "deg":r["first_overlap"]["deg"], "pairs":r["first_overlap"]["pairs"]})
    paths = ["frame/placement.json","frame/motion-check.json","assembly/parts.json","validation/gravity.json"]
    return {"source_config":release["configuration_sha256"], "source_sha256": {
        s:hashlib.sha256((out/s).read_bytes()).hexdigest() for s in paths},
        "joint_order": list(joints), "joints":records, "bodies":bodies, "visuals":shapes,
        "sole_hulls_mm":soles,"zero":grav["reference_zero"], "stand":standing, "sweep_next_contact":witnesses,
        "combined":groups, "cad_component_bodies":component_bodies, "units":"CAD coordinates millimetres, angles degrees, A/2 release mass kg; coordinate order fixed by joint_order."}


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--cad-root",type=Path,default=Path(__file__).resolve().parents[3])
    args=cli.parse_args()
    result=capture(args.cad_root.resolve())
    dest=Path(__file__).with_name("cad_reference.json")
    dest.write_text(json.dumps(result,ensure_ascii=False,separators=(",",":"))+"\n")
    print(dest, len(result["visuals"]), "parts", len(result["bodies"]), "link mass records")
