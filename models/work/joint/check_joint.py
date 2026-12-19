"""Check C001 fit, fastener envelopes and sampled joint motion. Millimetres."""
import itertools
import json
from pathlib import Path
import sys

import cadquery as cq
import manifold3d as mf
import numpy as np
import trimesh

from build_joint import ROOT, OUT, cylinder, zhole, PARTS

DEST = ROOT/"outputs/validation"
ANGLE_RESOLUTION = 1
EPS_VOLUME = .008


def manifold(shape):
    vertices, triangles = shape.tessellate(.026, .085)
    tri = trimesh.Trimesh(vertices=[v.toTuple() for v in vertices], faces=triangles)
    tri.update_faces(tri.nondegenerate_faces())
    tri.remove_unreferenced_vertices()
    m = mf.Manifold(mf.Mesh(tri.vertices.astype(np.float32), tri.faces.astype(np.uint32)))
    assert m.status() == mf.Error.NoError
    return m


def nut(x,y,z):
    return cq.Workplane("XY").workplane(offset=z).center(x,y).polygon(6,6.35).extrude(2.4).val()


def all_hardware():
    # Envelope of protruding heads, tails and nuts. Threaded shanks inside the
    # holes are purposely omitted. Thin washer not included in quoted lengths.
    fixed, moving = [], []
    for x in (-4.9, 4.9,-16.4,16.4):
        for y in ((-34.2,14.2) if abs(x)<5 else (-34.2,)):
            top = 32.85 if abs(x)<5 else 33.55
            fixed += [zhole(x,y,2.85,top,top+1.65),nut(x,y,21.65),
                      zhole(x,y,1.5,top-12,21.65)]
    for x in (-6,6):
        for z in (14,26):
            fixed.append(cylinder(2.85,(x,-39,z),1.65,(0,1,0)))
            # All moving link fasteners seat flush inside the 90-degree countersinks.
        moving.append(zhole(x,24.5,2.85,51.4,53.05))
    for x,y in ((8.25,0),(-8.25,0),(0,8.25),(0,-8.25)):
        moving.append(zhole(x,y,2.85,50.4,52.05))
    moving.append(zhole(0,0,2.85,46.9,48.55))
    return tuple(manifold(cq.Compound.makeCompound(shapes)) for shapes in [fixed,moving])


def main():
    DEST.mkdir(parents=True,exist_ok=True)
    shapes={name: fn() for name,(fn,_,_) in PARTS.items()}
    meshes={name:manifold(s) for name,s in shapes.items()}
    fixed={n: meshes[n] for n in shapes if PARTS[n][1]=="fixed"}
    moving={n: meshes[n] for n in shapes if PARTS[n][1]=="moving"}
    fixed["fixed_hardware"],moving["moving_hardware"]=all_hardware()
    # 7x14 recessed 5264-4P plug keepouts + straight wire exit for first 16mm.
    plugs = [cq.Solid.makeBox(7,14,16,(x-3.5,-17.55-7,-16)) for x in (-10,10)]
    fixed["rear_plug_allowance"]=manifold(cq.Compound.makeCompound(plugs))
    # Additional envelopes are used for cross-module interference checks.
    clearance_dir=OUT/"clearance"
    clearance_dir.mkdir(exist_ok=True)
    for key,group in [("rear_plug_allowance",fixed),("fixed_hardware",fixed),("moving_hardware",moving)]:
        src=group[key].to_mesh()
        trimesh.Trimesh(vertices=src.vert_properties[:,:3],faces=src.tri_verts).export(clearance_dir/(key+".stl"))
    overlaps={}
    for n1,n2 in itertools.combinations({**fixed,**moving},2):
        pair={**fixed,**moving}
        # Purchased screw heads are outside of their seats. The CAD for the
        # shaft represents a driven subcomponent inside the housing STEP.
        v=(pair[n1]^pair[n2]).volume()
        if v>EPS_VOLUME: overlaps[f"{n1}/{n2}"]=round(v,4)
    # Drive shaft rotates with the horn, even though vendor envelope combines
    # it with the case. Cut the rotating shaft off above the fixed boss here.
    fixed["REF_SM30BL"]=manifold(shapes["REF_SM30BL"].cut(
        cq.Solid.makeBox(30,30,8,(-15,-15,40.1))))
    def combine(values):
        return mf.Manifold.batch_boolean(list(values),mf.OpType.Add)
    f,m=combine(fixed.values()),combine(moving.values())
    headroom={}
    for direction in (-1,1):
        for degree in range(1,181,ANGLE_RESOLUTION):
            a=direction*degree
            if (f ^ m.rotate((0,0,a))).volume()>EPS_VOLUME:
                pairs={}
                for nf,ff in fixed.items():
                    for nm,mm in moving.items():
                        v=(ff ^ mm.rotate((0,0,a))).volume()
                        if v>1e-5: pairs[f"{nf}/{nm}"]=round(v,4)
                headroom[str(direction)]=dict(first_collision_deg=a,
                                    clear_through_deg=a-direction*ANGLE_RESOLUTION,
                                    pairs=pairs)
                break
        else: headroom[str(direction)]=dict(clear_through_deg=direction*180)
    stats={"neutral_overlaps_mm3":overlaps,"sweep_increment_degrees":ANGLE_RESOLUTION,
           "single_module_sweep_with_fasteners_plug_allowance":headroom,
           "plug_keepout_mm_each":[7,14,16],"positive_intersection_threshold_mm3":EPS_VOLUME}
    print(json.dumps(stats,indent=2))
    (DEST/"joint_test.json").write_text(json.dumps(stats,indent=2)+"\n")
    assert not overlaps, "Fix neutral interference"


if __name__=="__main__":
    main()
