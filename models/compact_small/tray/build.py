"""Make a rigid rear battery shelf with unchanged cargo and standardized fasteners."""
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from shapely.geometry import LineString, Point
from shapely.ops import unary_union

OUT = Path(__file__).resolve().parents[1] / 'outputs/tray'
SIZE = np.array([28., 58., 90.])

def box(x1,x2,y1,y2,z1,z2):
    return cq.Solid.makeBox(x2-x1,y2-y1,z2-z1,(x1,y1,z1))

def side_section(shape,y,t):
    def boundary(coords):
        return cq.Wire.makePolygon([cq.Vector(x,y,z) for x,z in coords],close=True)
    return cq.Solid.extrudeLinear(boundary(shape.exterior.coords),
                                  [boundary(h.coords) for h in shape.interiors],cq.Vector(0,t,0))

def make(scale):
    ratio = scale / 1.8
    ears = np.array([[-64.5,238.0],[-41.1,198.1]])*ratio
    pickup_y = 46.*ratio
    # Bring the pack rearward as the feet shorten; the tray stays within the
    # heel projection. Its usable space, wall stock and fasteners stay full size.
    rear=-80.5*ratio-3.5
    forward=rear+38.0
    floor=115.0*ratio
    half_width=33.5
    landing=floor+58.
    joint=(rear+5.5,landing)
    cells=[box(rear,rear+2.6,-half_width,half_width,floor,floor+71.),
           box(rear,forward,-half_width,half_width,floor,floor+3.),
           box(forward-2.6,forward,-half_width,half_width,floor,floor+9.)]
    cuts=[]
    for side in [-1,1]:
        a,b=sorted((side*(half_width-2.6),side*half_width))
        strip=unary_union([LineString([(rear+4,floor+4),(rear+4,floor+66)]).buffer(3.),
                           LineString([(rear+4,floor+4),(forward-3,floor+4)]).buffer(3.),
                           LineString([(rear+4,floor+37),(forward-3,floor+4)]).buffer(2.5)])
        cells.append(side_section(strip,a,b-a))
        a,b=sorted((side*(pickup_y-3.5),side*pickup_y))
        outer=unary_union([LineString([*ears,joint,ears[0]]).buffer(4.2),
                           *[Point(*p).buffer(6.8) for p in ears]])
        cells.append(side_section(outer,a,b-a))
        a,b=sorted((side*(half_width-3.3),side*(pickup_y-1.5)))
        cells.append(box(rear+1.0,rear+9.5,a,b,landing-9.,landing+3.))
        for x,z in ears:
            cuts.append(cq.Solid.makeCylinder(1.7,10,(x,side*(pickup_y-5.0),z),(0,side,0)))
    for z in [floor+24.,floor+55.]:
        for y in [-25.,25.]:
            cuts.append(box(rear-2,rear+4.,y-2.4,y+2.4,z-6.5,z+6.5))
    cuts.append(box(rear-2,rear+3.1,-11,11,floor+15.,floor+43.))
    # When both hips rotate inwards the opposing knee horn sweeps past
    # the lower outboard edges. Retain a 54.6 mm wide continuous shelf
    # and let only the lowest 22 mm of each side rail step inboard.
    for side in [-1,1]:
        a,b=sorted((side*27.3,side*(half_width+2)))
        cuts.append(box(rear-2,forward+2,a,b,floor-2,floor+22.0))
    solid=cells[0].fuse(*cells[1:]).cut(*cuts).clean()
    assert solid.isValid() and len(solid.Solids())==1
    cargo_min=np.array([rear+3.7,-SIZE[1]/2,floor+3.15])
    data=dict(name='rear_tray',motion=None,material='PETG',volume_mm3=solid.Volume(),
              holes_XZ_mm=ears.tolist(),tab_mating_plane_abs_y_mm=pickup_y,tab_thickness_mm=3.5,
              grip_mm=9.5,strap_slot_mm=[4.8,13],cargo_size_xyz_mm=SIZE.tolist(),
              cargo_min_mm=cargo_min.tolist(),cargo_center_mm=(cargo_min+SIZE/2).tolist(),
              attachment='Four M3x14 low button heads from skin into plain nuts inboard of tray ears.')
    return solid,data

if __name__=='__main__':
    scale=json.loads((OUT.parent/'frame/placement.json').read_text())['scale']
    solid,data=make(scale)
    for extension in ['step','stl']:
        cq.exporters.export(solid,str(OUT/('rear_tray.'+extension)),tolerance=.045,angularTolerance=.13)
    mesh=trimesh.load_mesh(OUT/'rear_tray.stl')
    assert mesh.is_volume and len(mesh.split())==1
    mesh.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2,[0,1,0]))
    mesh.apply_translation(-mesh.bounds[0])
    mesh.export(OUT/'print/rear_tray.stl')
    (OUT/'tray.json').write_text(json.dumps(data,indent=2)+'\n')
    print('Tray',round(data['volume_mm3']/1000,2),'cm3, cargo centre',data['cargo_center_mm'])
