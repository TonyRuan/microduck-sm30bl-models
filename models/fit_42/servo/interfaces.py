"""Independent cylindrical feature readback from STEP surfaces, in mm."""
from pathlib import Path
import json, math
import cadquery as cq
HERE=Path(__file__).resolve().parent
PARTS=HERE.parents[1]/'compact_small/outputs/joint/parts'
def read(name):
    path=HERE/'parts'/(name+'.step')
    if not path.is_file():path=PARTS/(name+'.step')
    obj=cq.importers.importStep(str(path)).val()
    holes=set()
    for f in obj.Faces():
        if f.geomType()!='CYLINDER':continue
        c=f._geomAdaptor();n=c.Axis().Direction().Coord()
        if abs(n[2])<.999:continue
        x,y,_=c.Location().Coord()
        holes.add(tuple(round(float(z),6) for z in (x,y,2*c.Radius())))
    return obj,sorted(holes)
def check(name,expected):
    shape,rows=read(name)
    missing=set(expected)-set(rows)
    if missing:raise RuntimeError((name,missing))
    box=shape.BoundingBox()
    return dict(expected_matched=expected,extents_z_mm=[box.zmin,box.zmax],valid=shape.isValid())
if __name__=='__main__':
    ear=lambda d:[(x,y,d) for x in (-4.9,4.9) for y in (-34.2,14.2)]
    horn=lambda d:[(x,y,d) for x,y in ((-8.25,0),(8.25,0),(0,-8.25),(0,8.25))]
    body={'F01_fixed_saddle':ear(3.4)+[(0,0,10.15),(0,0,8.3),(-9.35,0,2.24),(9.35,0,2.24)],
          'REF_SM30BL_case':ear(3.5),'REF_SM30BL_horn':horn(3.0)+[(0,0,23.),(0,0,3.2)],
          'F02_moving_fork':[(0,0,5.12),(0,0,3.4),(-5,19,4.),(5,19,4.)],
          'F03_drive_cheek':horn(3.4)+[(0,0,7.1),(-5,19,3.4),(5,19,3.4)],
          'F04_bearing_cover':[(0,0,8.3),(-9.35,0,2.24),(9.35,0,2.24)],
          'REF_5x3p2x8_sleeve':[(0,0,4.985),(0,0,3.2)],
          'REF_MR105ZZ':[(0,0,10.),(0,0,5.)]}
    result={name:check(name,rows) for name,rows in body.items()}
    data={'feature_format':'design [x_mm,y_mm,diameter_mm] matched against each exported STEP cylindrical surface. REF = reconstructed hardware, not a supplier STEP or measured part.','steps':result}
    (HERE/'interfaces.json').write_text(json.dumps(data,indent=2)+'\n')
    print(sum(len(items) for items in body.values()),'STEP features verified')
