"""Create bed-oriented structural prints and one fit coupon in millimetres."""
import json
import numpy as np
import trimesh
import cadquery as cq
from build import OUT,box,dz,hexprism

def coupon():
    raw=box(0,82,0,18,0,7)
    cuts=[dz(d/2,-1,8,x,9) for x,d in [(8,10),(24,10.15),(40,10.3)]]
    # Pocket index 1, 2, 3.
    for i,x in enumerate([8,24,40],1):
        for j in range(i):cuts.append(dz(.72,-1,8,x+(j-(i-1)/2)*2.35,0))
    for x,af,through,depth in [(54,5.8,3.4,3.0),(64,4.25,2.24,2.1)]:
        cuts.extend([dz(through/2,-1,8,x,9),hexprism(af,depth+.1,(x,9,7-depth))])
    cuts.append(dz(2.0,.20,7.2,75,9))
    return raw.cut(*cuts).clean()

def main():
    target=OUT/'print';target.mkdir(exist_ok=True)
    cc=coupon()
    cq.exporters.export(cc,str(target/'FIT_coupon.stl'),tolerance=.025,angularTolerance=.1)
    turns={'F01_fixed_saddle':180,'F02_moving_fork':-90,'F03_drive_cheek':0,'F04_bearing_cover':180}
    details={}
    for name,ang in turns.items():
        m=trimesh.load_mesh(OUT/'parts'/(name+'.stl'))
        R=trimesh.transformations.rotation_matrix(np.deg2rad(ang),[1,0,0])
        m.apply_transform(R);delta=-m.bounds[0];m.apply_translation(delta);R[:3,3]+=delta
        f=target/(name+'.stl');m.export(f)
        mm=trimesh.load_mesh(f)
        assert mm.is_volume and len(mm.split())==1
        mask=mm.triangles[:,:,2].max(axis=1)<.01
        details[name]=dict(local_to_print=R.round(6).tolist(),dimensions_mm=mm.extents.round(3).tolist(),
                          initial_bed_face_mm2=round(float(mm.area_faces[mask].sum()),2))
    (target/'print_placement.json').write_text(json.dumps(details,indent=2)+'\n')

if __name__=='__main__':main()
