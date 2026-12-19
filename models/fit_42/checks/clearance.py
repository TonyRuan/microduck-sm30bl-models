"""Measure inter-link clearances on actual poses, including the rear test cargo."""
from pathlib import Path
import argparse
import json
import sys
import time
import numpy as np
import fcl
import trimesh

HERE=Path(__file__).resolve().parent
PROJECT=HERE.parents[1]
WALK=HERE.parent/'training'
sys.path.insert(0,str(WALK))
from cad_guard import CadGuard
def closest(g,q,margin):
    mats=np.eye(3)+np.sin(q)[:,None,None]*g.skew+(1-np.cos(q))[:,None,None]*g.skew2
    trans=g.centers-np.einsum('nij,nj->ni',mats,g.centers)
    rot=[np.eye(3)]; vec=[np.zeros(3)]
    for i,p in enumerate(g.parents):
        vec.append(rot[p]@trans[i]+vec[p]);rot.append(rot[p]@mats[i])
    rr=np.asarray(rot)[g.node]
    mid=np.einsum('nab,nb->na',rr,g.mid)+np.array(vec)[g.node]
    half=np.einsum('nab,nb->na',np.abs(rr),g.half)
    a,b=g.pairs.T
    keep=(abs(mid[a]-mid[b])-half[a]-half[b]<margin).all(1)
    candidates=g.pairs[keep]
    transforms=[fcl.Transform(r,t) for r,t in zip(rot,vec)]
    for i in np.unique(candidates):
        g.objects[i].setTransform(transforms[g.node[i]])
    req=fcl.DistanceRequest(enable_nearest_points=True)
    for i,j in candidates:
        res=fcl.DistanceResult()
        dist=fcl.distance(g.objects[i],g.objects[j],req,res)
        if dist<margin:
            yield (g.names[i],g.names[j]),dist,res.nearest_points[0]

def run(n,output):
    g=CadGuard()
    meta=json.loads((WALK/'model/parameters.json').read_text())
    assert list(g.joint_names)==meta['joint_order']
    rng=np.random.default_rng(4127)
    poses=[('neutral',0.,np.zeros(15))]
    for key in ('verified',):
        with np.load(WALK/'results'/f'{key}.npz') as state:
            q=state['qpos'][:,7:];t=state['t']
            idx=np.unique(np.r_[0,q.argmin(0),q.argmax(0),np.arange(0,len(t),n)])
            poses.extend((key,float(t[i]),q[i]) for i in idx)
    out={};start=time.time()
    for index,(key,t,q) in enumerate(poses):
        for pair,dist,point in closest(g,q,1.5):
            if pair not in out or out[pair]['gap_mm']>dist:
                out[pair]=dict(pair=list(pair),gap_mm=float(dist),near_point_cad_mm=np.asarray(point).tolist(),source=key,time_s=t,angles_deg=np.round(np.degrees(q),5).tolist())
        if index%30==0:print(index,len(poses),len(out),round(time.time()-start,2),flush=True)
    rows=sorted(out.values(),key=lambda item:item['gap_mm'])
    data=dict(scope='Different bodies and modules, gaps below 1.5 mm, cargo and hardware included. Neutral, all single joint extrema and regular 100 ms samples. Excludes deformation and wiring.',pose_count=len(poses),pair_count=len(g.pairs),rows=rows)
    print(len(poses),[(x['pair'],round(x['gap_mm'],4)) for x in rows[:14]])
    output.write_text(json.dumps(data,indent=1)+'\n')
run(100,HERE/'clearance.json')
