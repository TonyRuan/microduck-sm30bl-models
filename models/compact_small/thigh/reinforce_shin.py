"""Fit a broad, gusseted shin between the knee fork and ankle housing."""
import hashlib,itertools,json,sys
from pathlib import Path
import numpy as np
import trimesh
import manifold3d as md

C=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(C/'frame'))
from bridges import pp,pbox,frame_box,mesh,cyl,vec
from verify import items_for,mesh_solids,motion_maps

OUT=C/'outputs/frame'
def bbox(s):return np.array(s.bounding_box()).reshape(2,3)
def plane_seats(s,ports):
    m=mesh(s);xyz=m.vertices.copy()
    for q in ports:
        n,u,v=[q[k] for k in ('normal','u','v')]
        d=xyz-q['center'];w=d@n
        mask=(abs(w)<.025)&(abs(d@u)<9.85)&(abs(d@v)<9.85)
        xyz[mask]+=(.012-w[mask])[:,None]*n
        for h in q['holes']:
            off=xyz-h
            height=off@n
            radius=np.linalg.norm(off-height[:,None]*n,axis=1)
            mask=(abs(height-3.5)<.045)&(radius<3.20)
            xyz[mask]+=(3.485-height[mask])[:,None]*n
    m.vertices=xyz.astype('float32')
    m.merge_vertices()
    m.update_faces(m.nondegenerate_faces(height=1e-10))
    m.remove_unreferenced_vertices()
    return m

def output_mesh(s,ports):
    for tol in (.045,.075,.12,.018,.19):
        q=s.simplify(tol)
        m=plane_seats(q,ports)
        # Sub-micron slivers occasionally collapse upon binary STL's required
        # float32 conversion. Seal only tiny STL seams and keep one outer solid.
        if not m.is_watertight:
            trimesh.repair.fill_holes(m)
        comps=sorted(m.split(only_watertight=False),key=lambda v:-v.volume)
        if (comps and comps[0].is_volume and
                sum(abs(v.volume) for v in comps[1:]) < .0003*s.volume()):
            return comps[0]
        if not m.is_watertight:
            m.merge_vertices(digits_vertex=4)
            m.update_faces(m.nondegenerate_faces(height=1e-9))
            trimesh.repair.fill_holes(m)
        if not m.is_volume:continue
        comps=sorted(m.split(),key=lambda v:-v.volume)
        if comps and sum(abs(v.volume) for v in comps[1:])<2. and comps[0].is_volume:return comps[0]
    raise RuntimeError('Unable to quantize the fitted body to a closed printable STL')

def build(name,state,items,obs):
    side=name.split('_')[0];sy=1 if side=='left' else -1
    j=state['joints'];row=state['links'][name];motion=row['motion']
    ports=[pp(j,q['joint'],q['local_port']) for q in row['ports']]
    a,b=[q['center'] for q in ports[:2]]
    originals=[pbox(q) for q in ports]
    # Broad integral flange and forward return form a deep gusset between
    # the orthogonal motor interfaces. Keep the new section out of the support
    # footprints and machine the nearby actuator swept volumes from its edges.
    ax=np.eye(3)
    if name.endswith('_shin'):
        upper=frame_box(a+[28,0,-3.3],ax,[5.,11.,3.3])
        lower=frame_box(b+[11.,0.,5.],ax,[4.,11.,7.5])
        blank=md.Manifold.batch_hull(originals+[upper,lower])
    elif name.endswith('_roll_pitch'):
        # Integrate both fixed-depth ports into the two sides of one deep
        # triangular gusset; the distal region wraps forward of the hip case.
        upper=frame_box(a+[4,sy*26,-1.5],ax,[8.,9.,9.])
        lower=frame_box(b+[11.,-sy*5.,7.],ax,[4.5,9.,10.])
        middle=frame_box(.5*(a+b)+[12.,0.,8.],ax,[9.5,7.,8.])
        blank=md.Manifold.batch_hull(originals+[upper,lower,middle])
    else:raise ValueError(name)
    cap=blank.volume()
    print(name,'blank',cap,flush=True)
    s=blank;bounds=bbox(blank);pad=.70
    cuts=[];seen=set()
    # Enumerate the usable larger frame limits plus working clearance on the
    # knee & ankle. Include other upper-chain transforms for deeply folded poses.
    baseline=json.loads((C.parent/'compact/outputs/frame/motion-check.json').read_text())['isolated']
    poses=[{}]
    for k,v in baseline.items():
        if k==side+'_knee':
            lo,hi=(-87,51) if side=='left' else (-51,87)
        elif k==side+'_ankle':
            lo,hi=(-56,75) if side=='left' else (-75,56)
        else:
            lo,hi=[v[i]['last_clear_test_deg'] for i in ('-1','1')]
        seq=set(range(0,hi+1,2))|set(range(0,lo-1,-2))|{lo,hi}
        poses.extend({k:q} for q in seq if q)
    # Carry out the two-sided symmetrical envelope, with explicitly sampled poses.
    # Subtract each contact patch from the remaining stock, retaining only the
    # largest connected body. Pads are re-established on their nominal datums.
    for q in poses:
        maps=motion_maps(j,q);inv=np.linalg.inv(maps[motion])
        for item in items:
            k=item['name']
            if k==name:continue
            t=inv@maps[item['motion']]
            key=(k,t[:3].round(7).tobytes())
            if key in seen:continue
            seen.add(key)
            w=item['corners']@t[:3,:3].T+t[:3,3]
            if (w.max(axis=0)<bounds[0]-pad).any() or (w.min(axis=0)>bounds[1]+pad).any():continue
            if k not in obs:obs[k]=mesh_solids(item['raw'])
            obj=obs[k].transform(t[:3])
            if s.min_gap(obj,pad+.05)>pad:continue
            # Sweep margin is cut via small axis-aligned translations with the
            # original exact shape. Nominal port faces are restored below.
            thick=('expanded',k)
            if thick not in obs:
                obs[thick]=md.Manifold.batch_boolean([obs[k].translate(l) for l in
                    [(0,0,0),(pad,0,0),(-pad,0,0),(0,pad,0),(0,-pad,0),(0,0,pad),(0,0,-pad)]],md.OpType.Add)
            clip=obs[thick].transform(t[:3])
            reduced=s-clip
            if s.volume()-reduced.volume()>.005:
                cuts.append([k,q,round(s.volume()-reduced.volume(),2)])
                s=reduced.simplify(.035)
    blocks=[]
    for p in ports:
        n=p['normal']
        for h in p['holes']:
            blocks.extend([cyl(h-n*2,h+n*5,1.7),cyl(h+n*3.5,h+n*39,3.1)])
    s=md.Manifold.batch_boolean([s]+originals,md.OpType.Add)-md.Manifold.batch_boolean(blocks,md.OpType.Add)
    pieces=sorted(s.decompose(),key=lambda v:-v.volume())
    raw=pieces[0].to_mesh64()
    np.savez_compressed('/tmp/md-fit-stock-'+name+'.npz',vertices=raw.vert_properties,faces=raw.tri_verts)
    Path('/tmp/md-fit-log-'+name+'.json').write_text(json.dumps([cap,cuts]))
    m=output_mesh(pieces[0],ports)
    path=OUT/row['mesh'];m.export(path)
    print(name,'finished',m.volume,'lost independent',round(sum(v.volume() for v in pieces[1:]),3),flush=True)
    return dict(name=name,initial_blank_mm3=round(cap,3),final_mm3=round(m.volume,3),posed_material_relief_records=cuts,sha256=hashlib.sha256(path.read_bytes()).hexdigest())
if __name__=='__main__':
    state=json.loads((OUT/'placement.json').read_text());items=items_for(state['joints']);cache={}
    names=sys.argv[1:] or ['left_shin','right_shin']
    for name in names:
        if name=='trunk':
            from trunk_keel import make
            make()
            continue
        rec=build(name,state,items,cache)
        (OUT/(name+'_reinforcement.json')).write_text(json.dumps(rec,indent=2)+'\n')
