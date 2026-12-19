"""SM30BL series. Generate strict-subset relief trials from the accepted module STEPs."""
from pathlib import Path
import json,numpy as np,sys,hashlib
import cadquery as cq
import trimesh as tm
import manifold3d as md
D=Path(__file__).resolve().parent
ROOT=D.parents[1]; FIT=ROOT/'fit_42'
base=ROOT/'compact_small/outputs/joint'
N=['F01_fixed_saddle','F02_moving_fork','F03_drive_cheek','F04_bearing_cover']
paths=[base/'parts',FIT/'servo/parts',base/'parts',base/'parts']
study=D/'study'
placement=json.loads((base/'print/print_placement.json').read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def md_solid(mesh):
    s=md.Manifold(md.Mesh(np.array(mesh.vertices,dtype=np.float32),np.array(mesh.faces,dtype=np.uint32)))
    assert s.status()==md.Error.NoError,s.status()
    return s
def as_mesh(m):
    q=m.to_mesh()
    mesh=tm.Trimesh(q.vert_properties[:,:3],q.tri_verts)
    assert mesh.is_volume and len(mesh.split(only_watertight=False))==1
    return mesh
def f01(radius):
    # central relief kept inside the clear quadrilateral between the four hex pockets
    if radius<0:
        return cq.Workplane("YZ",origin=(-21,-10,17)).rect(-radius*2,-radius*2).extrude(42).edges("|X").fillet(.95).val().rotate((0,-10,17),(1,-10,17),45)
    return cq.Solid.makeCylinder(radius,42,(-21,-10,17),(1,0,0))
def f02(width,length,second=0):
    main=cq.Workplane('XZ',origin=(0,24.4,-.4)).slot2D(length,width,angle=90).extrude(5.8).val() if width else None
    if second:
        b=cq.Workplane('XY',origin=(0,12.1,-16)).slot2D(second+3,second,angle=90).extrude(7.2).val()
        return main.fuse(b) if main else b
    return main
specs={
'SD':(0,(-3.4,)),'SE':(0,(-3.5,)),
'F05':(1,(0,0,5.)),'F06':(1,(0,0,6.)),'F07':(1,(0,0,7.)),

'S36':(0,(3.6,)),'S44':(0,(4.4,)),'S30':(0,(3.0,)),
'F5':(1,(5.,13.,0)),'F7':(1,(7.,13.,0)),'F75':(1,(7.,13.,5.)),'F96':(1,(9.,13.,6.))}
def trial(tag):
    i,params=specs[tag];name=N[i];src=paths[i]/name
    dest=study/tag;dest.mkdir(exist_ok=True)
    step=cq.importers.importStep(str(src.with_suffix('.step'))).val()
    orig=tm.load_mesh(src.with_suffix('.stl'))
    m0=md_solid(orig)
    tool=[f01,f02][i](*params)
    shape=step.cut(tool).clean()
    assert shape.isValid() and len(shape.Solids())==1
    cq.exporters.export(shape,str(dest/(name+'.step')))
    cq.exporters.export(tool,str(dest/'tool.stl'),tolerance=.01,angularTolerance=.08)
    toolmesh=tm.load_mesh(dest/'tool.stl')
    m1=m0-md_solid(toolmesh)
    model=as_mesh(m1)
    f=dest/(name+'.stl')
    model.export(f)
    reload=tm.load_mesh(f)
    ms=md_solid(reload)
    assert reload.is_volume and len(reload.split(only_watertight=False))==1
    assert (ms-m0).volume()<.005
    assert abs(shape.Volume()-reload.volume)/shape.Volume()<.001
    transform=np.array(placement[name]['local_to_print'])
    reload.apply_transform(transform)
    p=dest/'print';p.mkdir(exist_ok=True)
    reload.export(p/f.name)
    final=tm.load_mesh(p/f.name);old=tm.load_mesh(FIT/'print/STL/joint'/f.name)
    assert final.is_volume and len(final.split(only_watertight=False))==1
    assert np.max(abs(final.bounds-old.bounds))<.001
    assert abs(final.volume-model.volume)<.007
    assert (md_solid(final)-md_solid(old)).volume()<.025
    cfg=dict(tag=tag,key=name,params=params,print_original_sha256=sha(FIT/'print/STL/joint'/f.name),new_cad_sha256=sha(f),
             print_sha256=sha(p/f.name),source_step_sha256=sha(src.with_suffix('.step')),
             original_mm3=orig.volume,current_mm3=model.volume,delta_solid_g=(orig.volume-model.volume)*.00127,
             new_step_volume_mm3=shape.Volume(),spill_mm3=(ms-m0).volume(),spill_print_mm3=(md_solid(final)-md_solid(old)).volume(),
             local_to_print=transform.tolist(),center_mm=model.center_mass.tolist(),
             unit_inertia_m2=(model.moment_inertia/model.volume*1e-6).tolist())
    (dest/'audit.json').write_text(json.dumps(cfg,indent=2)+'\n')
    print(tag,cfg['delta_solid_g'],cfg['spill_mm3'],cfg['spill_print_mm3'],flush=True)
if __name__=='__main__':
    for tag in sys.argv[1:] or specs:trial(tag)
