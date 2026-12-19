"""Find substantial bodies connected only through thin material at printer scale.

Parallel rays classify interior intervals. Six-connected components then identify
whether material thicker than the indicated erosion radius has a continuous core.
"""
from pathlib import Path
import numpy as np
from scipy import ndimage
from trimesh.ray.ray_pyembree import RayMeshIntersector
import trimesh
import json
HERE=Path(__file__).resolve().parent


def rasterize(mesh,pitch):
    ray=RayMeshIntersector(mesh)
    low=mesh.bounds[0]-pitch*1.727
    high=mesh.bounds[1]+pitch*1.73
    size=np.ceil((high-low)/pitch).astype(int)
    xx,yy=np.mgrid[:size[0],:size[1]]
    origins=np.column_stack((xx.ravel(),yy.ravel(),np.zeros(xx.size)))*pitch+low
    directions=np.zeros_like(origins);directions[:,2]=1
    pts,idx,face=ray.intersects_location(origins,directions,multiple_hits=True)
    depths=np.ceil((pts[:,2]-low[2])/pitch).astype(int)
    mode=np.zeros((size[0]*size[1],size[2]),np.int8)
    np.add.at(mode,(idx,depths),np.where(mesh.face_normals[face,2]<0,1,-1))
    np.cumsum(mode,axis=1,out=mode)
    bad=np.where(mode[:,-1]!=0)[0]
    mode[bad]=0
    return (mode>0).reshape(size),low,len(bad)


def study(path,pitch=.35):
    mesh=trimesh.load_mesh(path)
    mask,start,bad=rasterize(mesh,pitch)
    volume=mask.sum()*pitch**3
    results={}
    for count in [0,1,2,3]:
        if count:
            eroded=ndimage.minimum_filter(mask,size=3,mode='constant')
            mask=eroded
        labels,n=ndimage.label(mask)
        sizes=np.bincount(labels.ravel())[1:]*pitch**3
        key=f'{pitch*count:.2f}'
        results[key]=dict(core_groups_above_100mm3=int((sizes>100).sum()),
                          max_five_mm3=np.sort(sizes)[::-1][:5].round(2).tolist())
    return dict(name=path.stem,voxel_size_mm=pitch,discarded_ambiguous_columns=bad,
                raster_volume_error_percent=round(float(100*(volume/mesh.volume-1)),4),cubic_erosion=results)


if __name__=='__main__':
    records=[]
    for path in sorted((HERE.parent/'STL').rglob('*.stl')):
        if path.parent.name=='skin' and not path.stem.endswith('_foot'):continue
        row=study(path)
        records.append(row)
        print(path.stem,row['raster_volume_error_percent'],[q['max_five_mm3'][:2] for q in row['cubic_erosion'].values()],flush=True)
    (HERE/'core.json').write_text(json.dumps(records,indent=2)+'\n')
