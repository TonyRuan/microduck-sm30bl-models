"""Compare nominal static assembly for positive-volume overlaps, including rigidly fixed pieces."""
import sys,json,os
from pathlib import Path
import numpy as np
import trimesh
import fcl
import manifold3d as md
HERE=Path(__file__).resolve().parent
BASE=HERE.parents[1]/'compact_small/walking'
GUARD=Path(sys.argv[1]) if len(sys.argv)>1 else BASE/'cad_guard'
meta=json.loads((GUARD/'geometry.json').read_text())['components']
raw=np.load(GUARD/'triangles.npz')
names=[c['name'] for c in meta]
def build(i):
    v=raw[f'v{i}'];f=raw[f'f{i}']
    tr=trimesh.Trimesh(v,f,process=False)
    obj=fcl.BVHModel();obj.beginModel(len(v),len(f));obj.addSubModel(v,f);obj.endModel()
    return tr,fcl.CollisionObject(obj)
meshes,objects=zip(*(build(i) for i in range(len(names))))
solids={}
def solid(i):
    if i not in solids:
        li=[]
        for t in meshes[i].split(only_watertight=False):
            s=md.Manifold(md.Mesh64(np.asarray(t.vertices,dtype=float,order='C'),np.array(t.faces,dtype=np.uint64,order='C')))
            if s.status()!=md.Error.NoError:raise RuntimeError((i,names[i],s.status()))
            li.append(s)
        solids[i]=md.Manifold.batch_boolean(li,md.OpType.Add)
    return solids[i]
bounds=np.array([m.bounds for m in meshes]);a,b=np.triu_indices(len(names),1)
ix=(np.minimum(bounds[a,1],bounds[b,1])-np.maximum(bounds[a,0],bounds[b,0])>1e-4).all(1)
req=fcl.CollisionRequest()
out=[]
for i,j in zip(a[ix],b[ix]):
    if not fcl.collide(objects[i],objects[j],req,fcl.CollisionResult()):continue
    overlap=solid(i)^solid(j)
    vol=overlap.volume()
    if vol>.0001:
        pieces=overlap.decompose()
        thickness=[]
        for piece in pieces:
            if piece.volume()<1.e-10:continue
            v=np.array(piece.to_mesh64().vert_properties)[:,:3]
            _,_,rot=np.linalg.svd(v-v.mean(0),full_matrices=False)
            thickness.append(np.min(np.ptp(v@rot.T,axis=0)))
        out.append(dict(first=names[i],second=names[j],overlap_mm3=round(vol,7),max_sliver_thickness_mm=float(max(thickness,default=0))))
out.sort(key=lambda r:-r['overlap_mm3'])
print('pairs tested',len(a),'potential',ix.sum(),'overlap',len(out));print(*out[:25],sep='\n')
Path(sys.argv[2] if len(sys.argv)>2 else HERE/'static_initial.json').write_text(json.dumps(dict(pairs=len(a),candidates=int(ix.sum()),intersections=out),indent=2)+'\n')
