"""Recheck every recorded 1 ms pose at full external CAD resolution."""
from pathlib import Path
import numpy as np, json,hashlib
from concurrent.futures import ProcessPoolExecutor
import argparse
from cad_guard import CadGuard
ROOT=Path(__file__).resolve().parent
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check(task):
    trace,start,end=task
    guard=CadGuard()
    names=json.loads((ROOT/'model/parameters.json').read_text())['joint_order']
    assert tuple(names)==guard.joint_names
    with np.load(trace) as f:q=f['qpos'][start:end,7:]
    hits=[]
    for i,a in enumerate(q,start):
        h=guard.contacts(a)
        if h:hits.append([i,h])
    return hits
if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--trace',type=Path,default=ROOT/'results/verified.npz')
    cli.add_argument('--workers',type=int,default=4)
    args=cli.parse_args()
    with np.load(args.trace) as f:ts=f['t']
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        bounds=np.linspace(0,len(ts),args.workers+1,dtype=int)
        hits=sum(pool.map(check,[(args.trace,int(a),int(b)) for a,b in zip(bounds,bounds[1:])]),[])
    r=dict(trace_sha256=digest(args.trace),triangles_sha256=digest(ROOT/'cad_guard/triangles.npz'),
           samples=len(ts),duration_s=float(ts[-1]),sample_dt_s=float(ts[1]-ts[0]),
           samples_with_overlap=len(hits),first_hits=hits[:25])
    print(r);args.trace.with_name(args.trace.stem+'_full_cad.json').write_text(json.dumps(r,indent=2)+'\n')
