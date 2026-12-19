"""One load-bearing outer cheek per thigh, joining the two neighbouring motor cases."""
import json
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf
from shapely.geometry import LineString
from shapely.ops import polygonize
import trimesh

ROOT=Path(__file__).resolve().parents[2]
SRC=ROOT/'sources/microduck'
OUT=ROOT/'compact_small/outputs/thigh'
FIXED_FACE=19.5
REAR_CLEAR=16.6  # 15.4 mm printed rear blade plus 1.2 mm geometric clearance
PLATE=3.0
PAD=3.5
WEB=6.8


def loc(M):
    t=gp_Trsf();t.SetValues(*np.asarray(M)[:3].flatten());return cq.Location(t)


def cuboid(a,b):
    lo=np.minimum(a,b);hi=np.maximum(a,b)
    return cq.Solid.makeBox(*map(float,hi-lo),tuple(lo))


def contour():
    model=json.loads((SRC/'neutral-geometry.json').read_text())
    part=next(p for p in model['visual_parts'] if p['mesh']=='upper_leg_left')
    mesh=trimesh.load_mesh(SRC/'assets/upper_leg_left.stl')
    mesh.apply_scale(1000);mesh.apply_transform(part['matrix'])
    lines=trimesh.intersections.mesh_plane(mesh,(0,1,0),(0,69.8,0))
    polys=polygonize([LineString(np.round(s[:,[0,2]],5)) for s in lines])
    outer=max(polys,key=lambda p:p.area).exterior.simplify(.07)
    return np.asarray(outer.coords)[:-1]


def prism(points,extrusion):
    wire=cq.Wire.makePolygon([cq.Vector(*p) for p in points],close=True)
    return cq.Solid.extrudeLinear(wire,[],cq.Vector(*extrusion))


def local_flange(sign, back):
    # Flat 3.5 mm bolt pad and tapered return towards the outer plate. Relief
    # near the pivot leaves the rear moving branch room for angular travel.
    pad=cuboid((sign*FIXED_FACE,-20.5,-back-1),(sign*(FIXED_FACE+PAD),.5,27))
    relief=prism([(sign*(FIXED_FACE-2),y,z) for y,z in [(2,-back-2),(-10.3,-back-2),(-10.3,-1),(2,7)]],
                 (sign*9,0,0))
    pad=pad.cut(relief)
    # Two triangular gussets transfer shear from the motor-side tab into
    # the wide cheek. They face outwards, leaving the housing bore clear.
    for y in (-20,-12.7):
        pts=[(sign*x,y,z) for x,z in [(FIXED_FACE+3,-back-1.2),(FIXED_FACE+9.3,-back-1.2),(FIXED_FACE+3.4,8.2),(FIXED_FACE+3,8.2)]]
        pad=pad.fuse(prism(pts,(0,2,0)))
    cuts=[cq.Solid.makeCylinder(1.68,10,(sign*(FIXED_FACE-2),y,z),(sign,0,0))
          for y in (-16,-4) for z in (11,23)]
    return pad.cut(*cuts).clean()


def build(side,placement):
    sign=1 if side=='left' else -1
    scale=placement['scale']
    shift=placement['official_trunk_shift_before_scaling'][2]
    plane_y=max(abs(placement["joints"][side+"_"+k]["matrix"][1][3]) for k in ("hip_pitch","knee"))+REAR_CLEAR
    pts=[(a*scale,sign*plane_y,(b+shift)*scale) for a,b in contour()]
    cheek=prism(pts,(0,sign*PLATE,0))
    solids=[cheek]; cuts=[]
    ports=[]
    for joint,port in [('hip_pitch',sign),('knee',-sign)]:
        j=placement['joints'][side+'_'+joint]
        matrix=np.array(j['matrix'])
        back=plane_y-abs(matrix[1,3])
        assert abs(abs(matrix[1,2])-1)<.001, 'Recheck axial packaging'
        where=loc(matrix)
        solids.append(local_flange(port,back).located(where))
        if joint == 'hip_pitch':
            # The shorter centres bring the shear web alongside two corners
            # of the saddle and servo case. Leave 0.4 mm at both interfaces.
            for x,y,extent in [(19.5,-21.,1.7),(14.,-30.,1.5)]:
                cuts.append(cuboid((port*(x-1.5),y-.5,12.8),
                                   (port*(x+.4),y+extent,21.2)).located(where))
        # Separate rounded apertures admit both rear connectors. The centre
        # inspection port provides a view of the independent idler bearing.
        for x in (-10,10):
            slot=cq.Workplane('XY').workplane(offset=-back-5).center(x,-17.55).slot2D(21,10,angle=90).extrude(13).val()
            cuts.append(slot.located(where))
        cuts.append(cq.Solid.makeCylinder(5.4,14,(0,0,-back-6),(0,0,1)).located(where))
        # Open the bit approach through any nearby return web. Holes retain
        # a complete 3.5 mm clamping land; no relief starts inside that land.
        for y in (-16,-4):
            for z in (11,23):
                # The opposed return is within the reach of a long driver.
                # Leave its clamping land intact and use a short 2 mm hex key.
                cuts.append(cq.Solid.makeCylinder(3.05,17,(port*(FIXED_FACE+PAD),y,z),(port,0,0)).located(where))
        holes=[(matrix@np.array([port*FIXED_FACE,y,z,1]))[:3].tolist() for y in (-16,-4) for z in (11,23)]
        ports.append({'joint':side+'_'+joint,'port':'fixed+' if port>0 else 'fixed-','holes':holes})
    # A direct shear web transmits force between the two case ports in their
    # mounting plane; it removes the long cantilever load path via the outer skin.
    hip=np.array(ports[0]['holes']).mean(0)
    knee=np.array(ports[1]['holes']).mean(0)
    hx,hy,hz=hip; kx,ky,kz=knee
    y_face=sign*(abs(hy)-WEB/2)
    outline=[(kx,kz-8.3),(kx+9,kz-8.3),(hx-8,hz-9.3),(hx+9.5,hz-6),
             (hx+9.5,hz-.2),(hx-9.5,hz-.2),(kx+7,kz+8.0),(kx,kz+8.0)]
    solids.append(prism([(x,y_face,z) for x,z in outline],(0,sign*WEB,0)))
    solid=solids[0].fuse(*solids[1:]).cut(*cuts).clean()
    assert solid.isValid() and len(solid.Solids())==1,(side,solid.isValid(),len(solid.Solids()))
    return solid,ports


def main():
    data=json.loads((ROOT/'compact_small/outputs/frame/placement.json').read_text())
    records=[]
    for side in ['left','right']:
        solid,ports=build(side,data)
        name=side+'_thigh'
        cq.exporters.export(solid,str(OUT/'STEP'/(name+'.step')))
        cq.exporters.export(solid,str(OUT/(name+'.stl')),tolerance=.05,angularTolerance=.10)
        mesh=trimesh.load_mesh(OUT/(name+'.stl'))
        assert mesh.is_volume and len(mesh.split())==1
        # Put the broad outer face down for a one-piece print.
        angle=-np.pi/2 if side=='left' else np.pi/2
        mesh.apply_transform(trimesh.transformations.rotation_matrix(angle,(1,0,0)))
        mesh.apply_translation(-mesh.bounds[0])
        mesh.export(OUT/'print'/(name+'.stl'))
        records.append(dict(name=name,motion=side+'_hip_pitch',mesh='compact_small/outputs/thigh/'+name+'.stl',
            step='compact_small/outputs/thigh/STEP/'+name+'.step',volume_mm3=solid.Volume(),material='PETG',
            center_mass_mm=list(solid.Center().toTuple()),ports=ports,thickness_mm=PLATE,pad_mm=PAD,inner_web_mm=WEB))
    (OUT/'parts.json').write_text(json.dumps(records,indent=2)+'\n')
    print([(p['name'],round(p['volume_mm3'])) for p in records])

if __name__=='__main__':
    main()
