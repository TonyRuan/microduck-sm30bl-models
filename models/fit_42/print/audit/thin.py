"""Opposite-face samples for CAD wall review, not a strength certificate."""
from pathlib import Path
import json
import numpy as np
import trimesh
from trimesh.ray.ray_pyembree import RayMeshIntersector
from scipy.spatial import cKDTree

HERE=Path(__file__).resolve().parent

def inspect(path):
    mesh=trimesh.load_mesh(path)
    rays=RayMeshIntersector(mesh)
    count=max(15000,int(mesh.area*1.6))
    samples,faces=trimesh.sample.sample_surface(mesh,count,seed=19428)
    normals=mesh.face_normals[faces]
    dest,idx,other=rays.intersects_location(samples-.003*normals,-normals,multiple_hits=False)
    distance=np.linalg.norm(dest-samples[idx],axis=1)
    angle=np.sum(normals[idx]*mesh.face_normals[other],axis=1)
    valid=(angle<-.94)&(distance>.003)
    dist=distance[valid]
    subset=dest[valid&(distance<.8)]
    evidence=[]
    if len(subset):
        tr=cKDTree(subset)
        near=tr.query_ball_point(subset,1.,return_length=True)
        order=np.argsort(-near)
        for i in order:
            if any(np.linalg.norm(subset[i]-np.array(row['print_mm']))<4 for row in evidence):continue
            evidence.append(dict(print_mm=subset[i].round(3).tolist(),count=int(near[i])))
            if len(evidence)>=3:break
    first=mesh.section([0,0,1],[0,0,.1])
    area=first.to_2D()[0].area if first else 0
    return dict(name=path.stem,sampled=count,opposite_rays=len(dist),p01_mm=round(float(np.percentile(dist,1)),3),
        p05_mm=round(float(np.percentile(dist,5)),3),first_layer_section_mm2=round(float(area),2),
        inside_08mm=int(np.sum(dist<.8)),inside_04mm=int(np.sum(dist<.4)),suspected_thin_regions=evidence)

if __name__=='__main__':
    rows=[inspect(path) for path in sorted((HERE.parent/'STL').rglob('*.stl'))]
    (HERE/'thickness.json').write_text(json.dumps(rows,indent=2)+'\n')
    for v in rows:
        print(v['name'],v['p01_mm'],v['inside_08mm'],v['inside_04mm'],v['first_layer_section_mm2'])
