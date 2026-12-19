import sys,hashlib,json
from pathlib import Path
import numpy as np,trimesh as tm,manifold3d as md
D=Path(__file__).resolve().parent;ROOT=D.parents[2]
F=ROOT/'fit_42'
sys.path.insert(0,str(F/'print/audit'))
from open_heads import as_mesh,solid,transform_for,pin
def save(p,info):p.write_text(json.dumps(info,indent=2,default=lambda x:x.tolist(),ensure_ascii=False,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def build(x=73.,z=145.,r=9.):
    old=F/'revisions/trunk.stl'
    base=solid(tm.load_mesh(old))
    pieces=[]
    for sign in (-1,1):
        root=md.Manifold.cube([1.4,6.,24.]).translate([60.98,sign*8-3,136.,])
        circle=md.Manifold.cylinder(6.,r,r,180).rotate((90.,0.,0.)).translate((x,sign*8+3,z))
        pieces.append((circle+root).hull())
    rail=pieces[0]+pieces[1]
    s=base+rail;diff=s-base
    collar=as_mesh(diff)
    mesh=as_mesh(s)
    p=D/'trunk.stl';mesh.export(p)
    (D/'print').mkdir(exist_ok=True)
    P=D/'print/trunk.stl'
    T=transform_for('frame','trunk')
    posed=mesh.copy();posed.apply_transform(T);T[:3,3]-=posed.bounds[0]
    posed.apply_translation(-posed.bounds[0]);posed.export(P)
    for f in (p,P):
        model=tm.load_mesh(f);print(f,model.volume,model.is_volume,len(model.split(only_watertight=False)))
        assert model.is_volume and len(model.split(only_watertight=False))==1
    new=solid(tm.load_mesh(p))
    lost=(base-new).volume()
    assert lost<.001
    delta=as_mesh(rail-base)
    assert delta.is_volume
    manifest=json.loads((ROOT/'compact_small/outputs/frame/placement.json').read_text())
    delta_block=[]
    for port in manifest['links']['trunk']['ports']:
        for h in port['holes']:
            n=np.array(port['normal'])
            op=pin(3.05,np.asarray(h),n,-75.,150.)
            delta_block.append(((new-base)^op).volume())
    print('added access block',delta_block)
    assert max(delta_block)<.001
    q=dict(base_sha256=sha(old),sha256=sha(p),print_sha256=sha(P),T=T,solid_gain_mm3=delta.volume,solid_delta_g=delta.volume*.00127,com_mm=delta.center_mass,unit_inertia_m2=delta.moment_inertia/delta.volume*1e-6,old_removed_mm3=lost,access_gain_mm3=delta_block,arc=[x,z,r],y_intervals_mm=[[-11,-5],[5,11]])
    save(D/'rail.json',q)
    print('delta',q['solid_delta_g'],q['com_mm'],q['unit_inertia_m2'])
if __name__=='__main__':build(*map(float,sys.argv[1:]))
