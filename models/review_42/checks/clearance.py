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
WALK=PROJECT/'compact_small/walking'
import os
sys.path.insert(0,str(HERE.parent/'training' if os.environ.get('PILOT') else WALK))
from cad_guard import CadGuard

def add_mesh(guard,name,t):
    bvh=fcl.BVHModel()
    bvh.beginModel(len(t.vertices),len(t.faces))
    bvh.addSubModel(np.ascontiguousarray(t.vertices),np.ascontiguousarray(t.faces))
    bvh.endModel()
    guard.objects.append(fcl.CollisionObject(bvh))
    guard.names.append(name)
    guard.node=np.append(guard.node,0)
    guard.mid=np.vstack([guard.mid,t.bounds.mean(0)])
    guard.half=np.vstack([guard.half,t.extents/2])
    guard.pairs=np.vstack([guard.pairs,[(i,len(guard.objects)-1) for i in range(len(guard.objects)-1) if guard.node[i]!=0]])

def with_cargo():
    g=CadGuard()
    cfg=json.loads((PROJECT/'compact_small/outputs/tray/tray.json').read_text())
    pack=trimesh.creation.box(extents=cfg['cargo_size_xyz_mm'])
    pack.apply_translation(cfg['cargo_center_mm'])
    add_mesh(g,'test_payload',pack)
    pieces=[]
    for side in (-1,1):
        for x,z in cfg['holes_XZ_mm']:
            for y,rad,h in ((7.65,2.85,1.65),(6.,1.5,14.),(-3.5,3.18,2.4)):
                piece=trimesh.creation.cylinder(rad,h,sections=48)
                piece.apply_transform(trimesh.transformations.rotation_matrix(np.pi/2,[1,0,0]))
                piece.apply_translation([x,side*(cfg['tab_mating_plane_abs_y_mm']+y-h/2),z])
                pieces.append(piece)
    add_mesh(g,'rear_screw_envelopes',trimesh.util.concatenate(pieces))
    return g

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
    g=with_cargo()
    meta=json.loads((WALK/'model/parameters.json').read_text())
    assert list(g.joint_names)==meta['joint_order']
    rng=np.random.default_rng(4127)
    poses=[('neutral',0.,np.zeros(15))]
    for key in ('ppo','walk'):
        with np.load(WALK/'results'/f'{key}.npz') as state:
            q=state['qpos'][:,7:];t=state['t']
            idx=np.unique(np.r_[0,q.argmin(0),q.argmax(0),rng.choice(len(t),n,replace=False)])
            poses.extend((key,float(t[i]),q[i]) for i in idx)
    out={};start=time.time()
    for index,(key,t,q) in enumerate(poses):
        for pair,dist,point in closest(g,q,1.5):
            if pair not in out or out[pair]['gap_mm']>dist:
                out[pair]=dict(pair=list(pair),gap_mm=float(dist),near_point_cad_mm=np.asarray(point).tolist(),source=key,time_s=t,angles_deg=np.round(np.degrees(q),5).tolist())
        if index%30==0:print(index,len(poses),len(out),round(time.time()-start,2),flush=True)
    rows=sorted(out.values(),key=lambda item:item['gap_mm'])
    data=dict(scope='Inter-link CAD surface gaps below 1.5 mm. Different modules only. Added tray screws and 28x58x90 test battery. Original rigid meshes, no print variation or cable bends. Discrete recorded poses, not interval bounds.',pose_count=len(poses),pair_count=len(g.pairs),joint_order=g.joint_names,results=rows)
    output.write_text(json.dumps(data,indent=2)+'\n')
    for r in rows[:18]:print(r['pair'],round(r['gap_mm'],4),r['source'],r['time_s'])

if __name__=='__main__':
    cli=argparse.ArgumentParser();cli.add_argument('--n',default=120,type=int);cli.add_argument('--out',type=Path,default=HERE/'clearance.json');args=cli.parse_args()
    run(args.n,args.out)
