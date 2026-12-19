"""Generate a small empirical pose box, then check all its corners and random poses."""
from pathlib import Path
from itertools import product
from collections import Counter
import argparse,hashlib,json,sys
import numpy as np
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent))
from geometry import Geometry

def check(sample,g):
    q=g.m.key_qpos[0].copy()
    pairs=Counter()
    first=None
    bad=0
    for angles in sample:
        q[7:]=angles
        found=g.check(q)
        if found:
            if first is None:first={'angle_deg':np.degrees(angles).round(4).tolist(),'pair':found[0]}
            bad+=1
            for a,b in found:pairs[(a,b)]+=1
    return dict(total=len(sample),intersecting=bad,first=first,pairs=[dict(pair=k,samples=val) for k,val in pairs.most_common()])

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--source',type=Path,default=D.parent/'results')
    args=parser.parse_args()
    g=Geometry(D.name)
    names=[g.m.joint(int(i)).name for i in g.m.actuator_trnid[:,0]]
    assert np.array_equal(g.m.jnt_qposadr[g.m.actuator_trnid[:,0]],np.arange(7,19))
    trials=('stand','walk','slow','fast','stop','push','push_r','turn','turn_r')
    rows=[]; trace={}
    for trial in trials:
        f=args.source/D.name/(trial+'.npz')
        with np.load(f) as a:
            rows.append(a['qpos'][:,7:].copy())
            trace[trial]=len(rows[-1])
    traj=np.degrees(np.vstack(rows))
    values=traj.reshape(-1,3)
    minima=np.floor(values.min(0)*2)/2-1.5
    maxima=np.ceil(values.max(0)*2)/2+1.5
    limits=np.tile(np.c_[minima,maxima],(4,1))
    seed=12122026
    rng=np.random.default_rng(seed)
    full=g.m.jnt_range[g.m.actuator_trnid[:,0]]
    assert (np.radians(limits[:,0])>full[:,0]).all() and (np.radians(limits[:,1])<full[:,1]).all()
    report=dict(order=names,seed=seed,scene_sha256=hashlib.sha256((D/'scene.xml').read_bytes()).hexdigest(),record_counts=trace,
                observed_deg=np.c_[traj.min(0),traj.max(0)].round(5).tolist(),limits_deg=limits.tolist(),model_deg=np.degrees(full).round(5).tolist())
    for kind,samples in [
        ('corners',np.radians(np.array(list(product(*limits))))),
        ('restricted_random',np.radians(rng.uniform(*limits.T,size=(8192,12)))),
        ('full_corners',np.array(list(product(*full)))),
        ('full_random',rng.uniform(*full.T,size=(12288,12)))]:
        result=check(samples,g)
        report[kind]=result
        print(kind,result['total'],result['intersecting'],result['first'],flush=True)
    (D/'range_report.json').write_text(json.dumps(report,indent=2)+'\n')
    assert not report['corners']['intersecting'] and not report['restricted_random']['intersecting']
    (D/'walk_limits_deg.json').write_text(json.dumps(dict(zip(names,limits.tolist())),indent=2)+'\n')
if __name__=='__main__':main()
