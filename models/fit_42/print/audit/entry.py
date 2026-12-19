"""Seek a collision-free lateral screw feed for obstructed straight approaches."""
import json
from pathlib import Path
import numpy as np
import trimesh
import fcl
from bolt_access import ports,Station,component,HERE

def swept_cylinder(start,normal,radius,height,move):
    tf=trimesh.geometry.align_vectors([0,0,1],normal)
    tf[:3,3]=start+normal*height/2
    mesh=trimesh.creation.cylinder(radius,height,sections=36,transform=tf)
    hull=trimesh.convex.convex_hull(np.vstack((mesh.vertices,mesh.vertices+move)))
    return hull

def hits(station,ids,mesh):
    low,high=mesh.bounds
    valid=ids[np.min(np.minimum(station.high[ids],high)-np.maximum(station.low[ids],low),axis=1)>.0001]
    if not len(valid):return False
    probe=component(mesh.vertices,mesh.faces)
    for i in valid:
        if fcl.collide(probe,station.solids[i],fcl.CollisionRequest(),fcl.CollisionResult()):return True
    return False

def search(station,joined,p,n):
    ids=np.array([i for i,name in enumerate(station.names) if name.removeprefix('skin/').split('/')[0] in joined])
    tf=trimesh.geometry.align_vectors([0,0,1],n)
    uv=tf[:3,:2]
    for offset in (.25,1.,2.,4.,6.,8.):
        start=p+n*(3.5+offset)
        if hits(station,ids,swept_cylinder(p+5.16*n,n,2.85,8+offset,np.zeros(3))):continue
        for inc in [0.,.2,.5,1.,1.5,2.,3.]:
            for k in range(0,36):
                a=k*2*np.pi/36
                step=uv@np.array([np.cos(a),np.sin(a)]) + inc*n
                delta=step/np.linalg.norm(step)*340
                head=swept_cylinder(start+8*n,n,2.85,1.65,delta)
                if hits(station,ids,head):continue
                shaft=swept_cylinder(start,n,1.5,8.,delta)
                if not hits(station,ids,shaft):return dict(outward=delta.round(3).tolist(),above_seat_mm=offset)
    return None

if __name__=='__main__':
    station=Station()
    entries=json.loads((HERE/'order.json').read_text())
    names={k:{k} for p in entries for k in (p['joint'],p['receiver'])}
    mounting={(p['joint'],name):p for name,p in ports()}
    results=[]
    for entry in entries:
        joint=entry['joint'];part=entry['receiver']
        new=names[joint]|names[part]
        for key in new:names[key]=new
        p=mounting[(joint,part)]; n=np.array(p['normal'])
        for idx in sorted(set(record[0] for record in entry['projection_120mm'])):
            center=np.array(p['holes'][idx-1]);result=search(station,new,center,n)
            print(joint,part,idx,result,flush=True)
            results.append(dict(joint=joint,receiver=part,hole=idx,route=result))
    (HERE/'side_entry.json').write_text(json.dumps(results,indent=2)+'\n')
