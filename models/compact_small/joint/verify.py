"""Measure neutral fits and sweep rotating fork against stationary interfaces."""
import json
from itertools import combinations
import numpy as np
import trimesh
import cadquery as cq
import manifold3d as mf
from build import OUT,ROOT,PARTS,cyl,box

def solid(shape):
    v,f=shape.tessellate(.02,.09)
    obj=trimesh.Trimesh(vertices=[p.toTuple() for p in v],faces=f)
    obj.update_faces(obj.nondegenerate_faces())
    obj.remove_unreferenced_vertices()
    return mf.Manifold(mf.Mesh(obj.vertices.astype('float32'),obj.faces.astype('uint32')))

def readmesh(p):
    m=trimesh.load_mesh(p)
    m.update_faces(m.nondegenerate_faces())
    m.remove_unreferenced_vertices()
    res=mf.Manifold(mf.Mesh(m.vertices.astype('float32'),m.faces.astype('uint32')))
    assert res.status()==mf.Error.NoError
    return res

def united(solids):
    return mf.Manifold.batch_boolean(list(solids),mf.OpType.Add)

def group_extent(s):
    return np.round(np.subtract(s.bounding_box()[3:],s.bounding_box()[:3]),3).tolist()

def head_envelopes():
    sets={}
    for side in [-1,1]:
        heads=[cyl(2.85,side*23.0,y,z,1.65,(side,0,0)) for y in [-16,-4] for z in [11,23]]
        sets[f'fixed_{"positive" if side>0 else "negative"}_port_heads']=cq.Compound.makeCompound(heads)
    sets['moving_port_heads']=cq.Compound.makeCompound([cyl(2.85,x,27.5,z,1.65,(0,1,0))
                                                       for x in [-5,5] for z in [11,23]])
    return sets

def sweep(fixed,moving):
    f,m=united(fixed.values()),united(moving.values())
    ends=[]
    for direction in [-1,1]:
        angle=None
        for step in range(1,181):
            q=direction*step
            if (f ^ m.rotate((0,0,q))).volume()>.008:
                angle=q
                break
        pairs={}
        if angle is not None:
            for a,s in fixed.items():
                for b,t in moving.items():
                    v=(s ^ t.rotate((0,0,angle))).volume()
                    if v>.001:pairs[f'{a} / {b}']=round(v,4)
        ends.append({'last_clear_deg':180*direction if angle is None else angle-direction,
                     'first_collision_deg':angle,'first_pairs_mm3':pairs})
    return ends

def main():
    data=json.loads((OUT/'joint_parts.json').read_text())
    parts={name:readmesh(OUT/rec['mesh']) for name,rec in data['parts'].items()}
    fixed={k:v for k,v in parts.items() if data['parts'][k]['group']=='fixed'}
    moving={k:v for k,v in parts.items() if data['parts'][k]['group']=='moving'}
    fixed['rear plug']=readmesh(OUT/'rear_plugs.stl')
    fixed['internal fixed bolts and nuts']=readmesh(OUT/'fixed_hardware.stl')
    moving['moving bolts and nuts']=readmesh(OUT/'moving_hardware.stl')
    allp={**fixed,**moving}
    clashes={}
    for a,b in combinations(allp,2):
        v=(allp[a]^allp[b]).volume()
        if v>.008:clashes[a+' / '+b]=round(v,5)
    v2=united(parts.values())
    olddir=ROOT/'outputs/joint'
    oldj=json.loads((olddir/'joint_parts.json').read_text())
    v1=united([readmesh(olddir/(k+'.stl')) for k in oldj['parts']])
    report=dict(threshold_mm3=.008,angles_step_deg=1,
                neutral_positive_overlap_mm3=clashes,
                bbox_v1_xyz_mm=group_extent(v1),bbox_v2_xyz_mm=group_extent(v2),
                v2_extent_minmax_mm=v2.bounding_box(),
                v1_added_structure_volume_cm3=round(sum(i['volume_mm3'] for k,i in oldj['parts'].items() if k.startswith('J'))/1000,3),
                v2_added_structure_volume_cm3=round(sum(i['volume_mm3'] for k,i in data['parts'].items() if k.startswith('F') or k=='REF_5x3p2x8_sleeve')/1000,3))
    report['module_sweep']=sweep(fixed,moving)
    # Include transverse 3.5mm plates of 20x20mm and external bolt heads only
    # as a generic reference. Actual link shapes and selected side vary per joint.
    heads=head_envelopes()
    for k,hw in heads.items():
        cq.exporters.export(hw,str(OUT/(k+'.stl')),tolerance=.04,angularTolerance=.12)
    moving['moving port heads']=solid(heads['moving_port_heads'])
    moving['sample moving plate']=solid(box(-8.5,8.5,24,27.5,7,27))
    port_test={}
    for s in [-1,1]:
        f=fixed.copy()
        f['fixed port heads']=solid(heads[f'fixed_{"positive" if s>0 else "negative"}_port_heads'])
        lo,hi=sorted([s*19.5,s*23.0])
        f['sample fixed plate']=solid(box(lo,hi,-20,0,7,27))
        port_test[str(s)]=sweep(f,moving)
    report['sample_3_5mm_link_plates_and_button_heads']=port_test
    report['virtual_plug_dimensions_mm']=[7,14,16]
    report['retainer_endfloat_mm']=.2
    report['notes']='Sweeps are isolated single-joint nominal rigid geometry. Virtual plug envelopes are included. External link shape, flexible cable loops, head screws and neighboring modules are evaluated in the whole-body assembly.'
    (OUT/'joint_checks.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)
    assert not clashes,'Neutral collision'

if __name__=='__main__':main()
