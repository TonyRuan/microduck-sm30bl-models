"""True-surface service and motion relief for the integral head stiffeners."""
import sys, json
from pathlib import Path
import numpy as np,manifold3d as md,trimesh
from head_braces import C,BASE,NAMES,source_path,mesh_solids,pp,cyl,cuboid,mesh,plane_seats,pbox
from verify import items_for,motion_maps

def fit(name,peers,state,extra_carrier_clearance=True):
    j=state['joints'];rec=state['links'][name];mo=rec['motion']
    path=BASE/rec['mesh'];m=trimesh.load_mesh(path);s=mesh_solids(m)
    orig=mesh_solids(trimesh.load_mesh(source_path(name)))
    ports=[pp(j,p['joint'],p['local_port']) for p in rec['ports']]
    bounds=np.array(m.bounds);roi=cuboid(bounds[0]-3,bounds[1]+3)
    # Restore exactly the baseline bolted pad rings after clearing the adjacent
    # hard-mounted motor, where bolted faces share a common nominal datum.
    lands=orig^md.Manifold.batch_boolean([pbox(p) for p in ports],md.OpType.Add)
    cuts=0;shapes={}
    def remove(key,angles):
        nonlocal s,cuts
        i=peers[key]
        if key not in shapes:shapes[key]=mesh_solids(i['raw'])
        shape=shapes[key];seen=set()
        for q in angles:
            h=motion_maps(j,q);t=(np.linalg.inv(h[mo])@h[i['motion']])[:3]
            uq=t.round(7).tobytes()
            if uq in seen:continue
            seen.add(uq)
            a=i['corners']@t[:,:3].T+t[:,3]
            if (a.max(0)<bounds[0]-.8).any() or (a.min(0)>bounds[1]+.8).any():continue
            shape2=shape.transform(t)^roi
            if shape2.is_empty() or s.min_gap(shape2,.75)>.72:continue
            off=.65
            # Convexify only the (usually submillimetre) contact islands. Treat
            # near misses with a small isotropic envelope as well.
            for shift in ((0,0,0),(off,0,0),(-off,0,0),(0,off,0),(0,-off,0),(0,0,off),(0,0,-off)):
                test=shape2.translate(shift)
                overlap=s^test
                for island in overlap.decompose():
                    if island.volume()<1e-12:continue
                    lo,hi=np.array(island.bounding_box()).reshape(2,3)
                    patch=shape2^cuboid(lo-2.,hi+2.)
                    if patch.is_empty():continue
                    cutter=patch.hull().minkowski_sum(md.Manifold.cube((1.25,)*3,True))
                    s=s-cutter;cuts+=1
    if name=='head_yaw_roll':
        for key in ['skin/head_L','skin/head_R','mouth/F01_fixed_saddle']:
            remove(key,[{'head_roll':a} for a in range(-15,16)])
        for key in ['head_yaw/F01_fixed_saddle','head_roll/F02_moving_fork']:
            remove(key,[{}])
    if name=='head_carrier':
        keys=['head_roll/fixed_positive_port_heads','mouth/fixed_positive_port_heads']
        if extra_carrier_clearance:keys.insert(0,'head_roll/REF_SM30BL_case')
        for key in keys:remove(key,[{}])
        if extra_carrier_clearance:
            remove('head_yaw_roll',[{'head_roll':a} for a in np.arange(-8.25,12.01,.25)])
    drills=[]
    for p in ports:
        n=p['normal']
        for point in p['holes']:
            drills += [cyl(point-n,point+3.55*n,1.7),cyl(point+3.50*n,point+5.24*n,3.0),cyl(point+5.13*n,point+23*n,1.50)]
    s=(s+lands)-md.Manifold.batch_boolean(drills,md.OpType.Add)
    solid=max(s.decompose(),key=lambda t:t.volume())
    for tolerance in [.04,.075,.11,.16,.21]:
        s0=solid.simplify(tolerance)
        tri=s0.to_mesh64()
        final=trimesh.Trimesh(vertices=np.asarray(tri.vert_properties[:,:3],dtype=np.float32),faces=tri.tri_verts)
        final.update_faces(final.nondegenerate_faces(height=1.e-10));final.remove_unreferenced_vertices()
        if final.is_volume and len(final.split())==1:break
    else: raise ValueError(('Non-volume after STL quantization',name))
    print(name,cuts,round(m.volume),round(final.volume),flush=True);final.export(path)

if __name__=='__main__':
    state=json.loads((BASE/'placement.json').read_text());r={i['name']:i for i in items_for(state['joints'])}
    for name in sys.argv[1:] or NAMES:fit(name,r,state)
