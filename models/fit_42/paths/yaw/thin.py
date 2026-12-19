"""Estimate opposing-face thickness for the rear-facing reinforced part of both hip carriers."""
from common import *
from scipy.spatial import cKDTree
def inspect(path):
    mesh=trimesh.load_mesh(path)
    obj=solid(mesh)
    # 12 probes per square millimetre before clipping. Both surfaces may be hit.
    count=int(mesh.area*12.)
    points,ids=trimesh.sample.sample_surface(mesh,count,seed=330)
    mask=(points[:,0]<-17.)&(points[:,2]>126.)&(points[:,2]<176.)
    points=points[mask];normals=mesh.face_normals[ids[mask]]
    rows=[]
    for p,n in zip(points,normals):
        hit=obj.ray_cast(p-.001*n,p-30.*n)
        if not hit or np.dot(n,hit[0].normal)>-.94:continue
        q=hit[0].position
        t=np.linalg.norm(p-q)
        if t>.003:rows.append([*((p+q)*.5).tolist(),t])
    xyz=np.array(rows);v=xyz[:,3]
    thin=xyz[v<.8];evidence=[]
    if len(thin):
        tr=cKDTree(thin[:,:3])
        m=tr.query_ball_point(thin[:,:3],1.,return_length=True)
        for i in np.argsort(-m):
            if any(np.linalg.norm(thin[i,:3]-q['xyz_mm'])<4. for q in evidence):continue
            evidence.append(dict(xyz_mm=thin[i,:3].round(3).tolist(),n=int(m[i]),width_mm=round(float(thin[i,3]),3)))
            if len(evidence)>=5:break
    stock=solid(trimesh.load_mesh(STOCK/path.name))
    added=np.array(stock.winding_number(np.ascontiguousarray(thin[:,:3])))==0
    info=dict(added_thin_centers=int(added.sum()),added_below_04=int((thin[added,3]<.4).sum()),name=path.stem,sha256=hashfile(path),probes=len(points),valid=len(rows),p01_mm=np.percentile(v,1),p05_mm=np.percentile(v,5),
        below_08=int((v<.8).sum()),below_04=int((v<.4).sum()),thin_evidence=evidence)
    print(info,flush=True);return info
if __name__=='__main__':
 out('thin.json',[inspect(D/(side+'_yaw_roll.stl')) for side in ('left','right')])
