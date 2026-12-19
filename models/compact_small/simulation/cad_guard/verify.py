"""Replay the pinned release CAD witnesses against the portable FCL checker."""
import hashlib
import json
import time
from pathlib import Path

import numpy as np

from cad_guard import CadGuard


def main():
    root=Path(__file__).resolve().parents[1]
    ref=json.loads((root/"checks/cad_reference.json").read_text())
    start=time.perf_counter()
    guard=CadGuard()
    assert tuple(ref["joint_order"])==guard.joint_names
    build_s=time.perf_counter()-start
    assert not guard.contacts(np.zeros(len(guard.joint_names)))
    counts={};mismatch=[]
    start=time.perf_counter()
    for amp,rows in ref["combined"].items():
        cases=positive=pair_hits=0
        for i,row in enumerate(rows):
            q=np.deg2rad(row["q_deg"])
            found={tuple(sorted(pair)) for pair in guard.contacts(q)}
            expected={tuple(sorted(pair)) for pair in row["cad_pairs"]}
            if found!=expected:
                mismatch.append({"amplitude_deg":amp,"index":i,"missing":sorted(expected-found),"extra":sorted(found-expected)})
            cases+=1;positive+=bool(found);pair_hits+=len(found)
        counts[amp]={"poses":cases,"with_intersection":positive,"pair_detections":pair_hits}
    out=dict(components=len(guard.names),tested=sum(v["poses"] for v in counts.values()),groups=counts,
             disagreements=mismatch,bvh_build_seconds=build_s,replay_seconds=time.perf_counter()-start,
             geometry_sha256=hashlib.sha256((root/"cad_guard/triangles.npz").read_bytes()).hexdigest())
    (root/"results/cad_guard.json").write_text(json.dumps(out,indent=2)+"\n")
    print(json.dumps({k:v for k,v in out.items() if k!="disagreements"}),len(mismatch),flush=True)
    if mismatch:raise RuntimeError(f"{len(mismatch)} sampled CAD pose labels differed")


if __name__=="__main__":
    main()
