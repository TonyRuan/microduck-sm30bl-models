"""Cross-check independent joint targets in the two tasks against as-built CAD surfaces."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from cad_guard import CadGuard
from training.env import MicroDuckEnv


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--count",type=int,default=200,help="Independent poses per task")
    parser.add_argument("--seed",type=int,default=709312)
    args=parser.parse_args()
    if args.count<1:parser.error("--count must be positive")
    guard=CadGuard()
    rng=np.random.default_rng(args.seed)
    stats={}
    for task in ("balance","track"):
        env=MicroDuckEnv(task=task,perturbations=False)
        env.reset(seed=args.seed)
        assert tuple(env.joint_names)==guard.joint_names
        results={k:0 for k in ("clear_in_both","flagged_in_both","missed_by_proxy","proxy_only")}
        examples={}
        for i in range(args.count):
            q=np.clip(env.qref+rng.uniform(-1.,1.,len(env.joint_names))*env.amplitude,env.lower,env.upper)
            env.data.qpos[env.qadr]=q
            mujoco.mj_forward(env.model,env.data)
            cad=guard.contacts(q)
            simple=[(env.model.geom(c.geom1).name,env.model.geom(c.geom2).name) for c in env.data.contact
                    if env.ground_id not in (c.geom1,c.geom2) and c.dist<=1.e-7]
            key=("flagged_in_both" if simple else "missed_by_proxy") if cad else ("proxy_only" if simple else "clear_in_both")
            results[key]+=1
            if key not in examples and key!="clear_in_both":
                examples[key]=dict(i=i,q_rad=q.tolist(),cad=cad[:4],proxy=simple[:4])
        env.close()
        stats[task]=dict(counts=results,examples=examples)
    doc=dict(seed=args.seed,samples_per_task=args.count,robot_xml_sha256=hashlib.sha256((ROOT/"model/robot.xml").read_bytes()).hexdigest(),
             scope="Independent uniform normalized policy targets, clipped to joint hard ranges about the loaded 14-degree reference. A kinematic sample; no claim that targets are reachable along an unobstructed path or dynamically followed. Positive if any non-ground surface contact.",tasks=stats)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(doc,indent=2)+"\n")
    print({k:v["counts"] for k,v in stats.items()},flush=True)


if __name__=="__main__":
    main()
