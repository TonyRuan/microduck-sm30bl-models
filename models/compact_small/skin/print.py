"""Lay out separately printable shells on the virtual 220 mm square bed, units mm."""
import json
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh
from common import OUT

def setup(n,v):
    lower=n.lower()
    if n in ('head_L','body_L'): R=Rotation.from_euler('x',90,degrees=True)
    elif n in ('head_R','body_R'): R=Rotation.from_euler('x',-90,degrees=True)
    elif n in ('face','eye_ring','camera_blank','lamp_blank'):R=Rotation.from_euler('y',-90,degrees=True)
    elif n=='lower_bill':
        # Align the broad sole of the bill instead of its sloping assembly axes.
        normal=np.array([.007,.010,.9999])
        R=Rotation.from_matrix(trimesh.geometry.align_vectors(normal,(0,0,1))[:3,:3])
    else:R=Rotation.identity()
    values=v@R.as_matrix().T
    if lower.startswith('head_'):
        # The nominal tip-to-rear 221 mm dimension fits the diagonal on its split face.
        candidates=[]
        for degrees in range(180):
            Z=Rotation.from_euler('z',degrees,degrees=True)
            d=np.ptp(values@Z.as_matrix().T,axis=0)
            candidates.append((max(d[:2]),degrees,Z))
        Z=min(candidates,key=lambda a:a[:2])[-1]; R=Z*R
    return R.as_matrix()
if __name__=='__main__':
    data=json.loads((OUT/'parts.json').read_text()); folder=OUT/'print'
    folder.mkdir(exist_ok=True)
    result=[]
    for r in data:
        name=r['part'];m=trimesh.load_mesh(OUT/r['mesh'])
        assert m.is_volume,name
        R=setup(name,m.vertices); xyz=m.vertices@R.T
        T=np.eye(4);T[:3,:3]=R;T[:3,3]=-xyz.min(0)
        m.apply_transform(T)
        assert np.all(m.extents <= [209,209,245])
        m.export(folder/(name+'.stl'))
        result.append(dict(part=name,world_to_print=T.tolist(),mm_extent=np.round(m.extents,2).tolist(),bed_area_mm2=round(m.area_faces[m.triangles[:,:,2].max(1)<.05].sum(),2)))
    (folder/'orientations.json').write_text(json.dumps(result,indent=2)+'\n')
