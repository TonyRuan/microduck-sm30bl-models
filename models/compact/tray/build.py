"""Open rear strap tray within the original battery region. Neutral world millimetres."""
import json
from pathlib import Path
import numpy as np
import cadquery as cq
import trimesh
from shapely.geometry import LineString
from shapely.ops import unary_union

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'compact/outputs/tray'
EARS=[(-64.5,238.0),(-41.1,198.1)]

def box(x1,x2,y1,y2,z1,z2):
    return cq.Solid.makeBox(x2-x1,y2-y1,z2-z1,(x1,y1,z1))

def side_section(shape,y,t):
    ext=cq.Wire.makePolygon([cq.Vector(x,y,z) for x,z in shape.exterior.coords],close=True)
    holes=[cq.Wire.makePolygon([cq.Vector(x,y,z) for x,z in h.coords],close=True) for h in shape.interiors]
    return cq.Solid.extrudeLinear(ext,holes,cq.Vector(0,t,0))

def make():
    # External edges lie inside the factory battery/support silhouette.
    # Tray is open above and forwards to accommodate different packs.
    cells=[box(-80.5,-77.9,-35,35,115.0,186.0),
           box(-80.5,-41.5,-35,35,115.0,118.0),
           box(-44.1,-41.5,-35,35,115.0,124)]
    cuts=[]
    for sy in [-1,1]:
        y0,y1=sorted((sy*32.4,sy*35))
        strip=unary_union([LineString([(-76,119),(-76,181)]).buffer(3.0),
                           LineString([(-76,119),(-45,119)]).buffer(3.0),
                           LineString([(-76,151),(-45,119)]).buffer(2.3)])
        cells.append(side_section(strip,y0,y1-y0))
        # Ligament triangle is continuous between the upper and lower factory
        # mounting sites without filling the electronics bay in between.
        u,v=EARS
        outer=unary_union([LineString([u,(-74,176),v,u]).buffer(4.2),
                           LineString([u,(-64.5,238.01)]).buffer(6.8),
                           LineString([v,(-41.1,198.11)]).buffer(6.8)])
        a,b=sorted((sy*42.5,sy*46))
        cells.append(side_section(outer,a,b-a))
        yy1,yy2=sorted((sy*31.6,sy*44.5))
        cells.append(box(-79,-71,yy1,yy2,164,178))
        for x,z in EARS:
            cuts.append(cq.Solid.makeCylinder(1.7,12,(x,sy*37,z),(0,sy,0)))
    for z in [139,170]:
        for y in [-26,26]:
            cuts.append(box(-82,-76,y-2.4,y+2.4,z-6.5,z+6.5))
    # Broad opening saves stock away from the strap anchors.
    cuts.append(box(-82,-77,-11,11,130,158))
    solid=cells[0].fuse(*cells[1:]).cut(*cuts).clean()
    assert solid.isValid() and len(solid.Solids())==1
    return solid
if __name__=='__main__':
    solid=make();base='rear_tray';cq.exporters.export(solid,str(OUT/(base+'.step')))
    cq.exporters.export(solid,str(OUT/(base+'.stl')),tolerance=.045,angularTolerance=.13)
    mesh=trimesh.load_mesh(OUT/(base+'.stl'));assert mesh.is_volume
    # Back wall lies on the bed; the two shell pick-up tabs may need supports.
    mesh.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2,[0,1,0]))
    mesh.apply_translation(-mesh.bounds[0]);mesh.export(OUT/'print'/('rear_tray.stl'))
    rec={'name':base,'motion':None,'material':'PETG','volume_mm3':solid.Volume(),'attachment':'To both body halves at y=±46 via four M3x14 button + plain nuts, head at |y|52. Upper and lower hole XZ coordinates are given below.','holes_XZ_mm':EARS,'grip_mm':9.5,'strap_slot_mm':[4.8,13]}
    (OUT/'tray.json').write_text(json.dumps(rec,indent=2)+'\n')
    print('Tray',solid.Volume()/1000,'cm³')
