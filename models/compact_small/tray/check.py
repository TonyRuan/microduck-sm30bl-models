"""Static fit of tray and rear bay against neighbouring shells, servos and links."""
import json,sys
from pathlib import Path
import manifold3d as mf
import numpy as np,trimesh
ROOT=Path(__file__).resolve().parents[2]; OUT=ROOT/'compact_small/outputs'
sys.path.insert(0,str(ROOT/'compact_small/tools'));from assemble import components
from reference import mesh_part

def solid(m):
    return mf.Manifold(mf.Mesh64(np.array(m.vertices),np.array(m.faces,dtype=np.uint64)))
def main():
    tray=solid(trimesh.load_mesh(OUT/'tray/rear_tray.stl'))
    data=json.loads((OUT/'tray/tray.json').read_text())
    size=data['cargo_size_xyz_mm'];origin=np.asarray(data['cargo_min_mm'])
    mount_y=data['tab_mating_plane_abs_y_mm']
    cargo=mf.Manifold.cube(size).translate(origin)
    screws=mf.Manifold()
    for side in [-1,1]:
        for x,z in data['holes_XZ_mm']:
            def cyl(y,r,h):return mf.Manifold.cylinder(h,r,r,48).rotate((side*90,0,0)).translate((x,side*y,z))
            # Include screw head, major diameter body, M3 plain nut and tail.
            screws+=cyl(mount_y+7.65,2.85,1.65)+cyl(mount_y+6,1.5,14)+cyl(mount_y-3.5,3.18,2.4)
    tests={'tray':tray,'sample_cargo':cargo,'tray_screw_envelopes':screws}
    overlaps={k:{} for k in tests}
    box=trimesh.Trimesh(vertices=tray.to_mesh().vert_properties[:,:3],faces=tray.to_mesh().tri_verts).bounds.copy()
    box[0]-=10;box[1]+=10
    for p in components(preview=True):
        if p['part']=='rear_tray':continue
        m=mesh_part(p)
        if np.any(np.minimum(box[1],m.bounds[1])<np.maximum(box[0],m.bounds[0])):continue
        b=solid(m)
        for k,s in tests.items():
            v=(s^b).volume()
            if v>.025:overlaps[k][p['name']]=round(v,3)
    self_fits={'cargo_to_tray':round((cargo^tray).volume(),3),'screws_to_tray':round((screws^tray).volume(),3)}
    r=dict(sample_cargo_xyz_mm=size,sample_cargo_min_mm=origin.tolist(),neutral_overlap_mm3=overlaps,internal_mm3=self_fits)
    print(json.dumps(r,indent=2));(OUT/'tray/fit.json').write_text(json.dumps(r,indent=2)+'\n')
    assert all(not v for v in overlaps.values()) and max(self_fits.values()) <= .025, r
if __name__=='__main__':main()
