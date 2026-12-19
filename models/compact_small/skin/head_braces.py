"""Fit integral gussets inside each head carrier's free-motion volume."""
from functools import lru_cache
import json,sys
from pathlib import Path
import numpy as np,manifold3d as md,trimesh
from scipy.ndimage import distance_transform_edt as edt, map_coordinates, gaussian_filter
from skimage.measure import marching_cubes
C=Path(__file__).resolve().parents[1];BASE=C/'outputs/frame'
sys.path.insert(0,str(C/'frame'));sys.path.insert(0,str(C/'thigh'))
from voxel import inside_grid
from verify import items_for,mesh_solids,motion_maps
from bridges import pp,cyl,cuboid,pbox,frame_box,mesh
from reinforce_shin import plane_seats
from replay import pose_list
NAMES=['head_yaw_roll','head_carrier','head_pitch_yaw']

def grid(lo,hi,dx):
    lo=np.floor(np.array(lo)/dx)*dx;hi=np.ceil(np.array(hi)/dx)*dx
    return [np.arange(l,h+.5*dx,dx) for l,h in zip(lo,hi)]

def source_path(name):
    # Reimport the tested neutral 3.5 mm attachment geometry before adding stiffeners.
    return C/'reference/head_link_meshes'/(name+'.stl')

def prepare(name,state,items,dx=1.25):
    j=state['joints'];rec=state['links'][name];mo=rec['motion']
    orig=trimesh.load_mesh(source_path(name));s=mesh_solids(orig)
    # A broad triangulated section follows the occupied route. The surrounding
    # true skin constrains the outer face, and the working volume carves relief.
    if name=='head_carrier':
        # A second diagonal follows the rear and outside of the head roll case,
        # around the protected motor sweep between the bolt seats.
        rail=[frame_box(c,np.eye(3),[6.,7.,11.]) for c in
              [(-29,-10,344),(-32,39,350),(-6,59,349),(29,56,350)]]
        blank=md.Manifold.batch_hull([s.hull(),*rail]).minkowski_sum(md.Manifold.cube((10,10,10),True))
    else:
        blank=s.hull().minkowski_sum(md.Manifold.cube((18,18,18),True))
    edges=grid(np.array(blank.bounding_box()[:3])-3,np.array(blank.bounding_box()[3:])+3,dx)
    mid=np.array([e[0]+dx*.5 for e in edges]); keep=inside_grid(mesh(blank),edges)
    local=inside_grid(orig,edges)
    if name!='head_carrier':keep &= edt(~local,sampling=dx)<14.0
    # Keep newly added print material behind the original head's exterior.
    from scipy.spatial import ConvexHull
    sg=C/'outputs/skin'
    pts=np.vstack([trimesh.load_mesh(sg/(n+'.stl')).vertices for n in ['head_L','head_R','face','lower_bill']])
    exterior=ConvexHull(pts).equations
    axes=np.array(np.where(keep)).T
    coords=axes*dx+mid
    if name!='head_pitch_yaw':
        keep3=np.all(coords@exterior[:,:3].T+exterior[:,3]<=-.65,axis=1)
        keep[tuple(axes[~keep3].T)]=False
    prior=json.loads((C.parent/'compact/outputs/frame/motion-check.json').read_text())['isolated']
    poses=[{}]
    for k in ('neck_pitch','head_pitch','head_roll','head_yaw','mouth'):
        lo,hi=[prior[k][ss]['last_clear_test_deg'] for ss in ['-1','1']]
        poses.extend({k:a} for a in sorted({lo,hi,*range(lo,hi+1,3)}) if a)
    old=json.loads((BASE/'replay-baseline.json').read_text());rng=pose_list(j)
    for amp in ['4','8','12']:
        poses.extend(q for i,q in enumerate(rng[amp]) if not old[amp][i])
    # The local distance grids are sampled in each moving obstacle's frame.
    # Grid margin accounts for interpolation and quantization of curved surfaces.
    margin=2.1
    relevant=[it for it in items if it['name']!=name and it['corners'][:,2].max()>215]
    H=[motion_maps(j,q) for q in poses]
    for item in relevant:
        item_name=item['name']
        m=item['raw'];lo,hi=m.bounds; pad=5.
        transforms={}
        for h in H:
            R=np.linalg.inv(h[item['motion']])@h[mo]
            # Physical motion sampled for each unique transformation only.
            transforms.setdefault(tuple(R[:3].round(5).ravel()),R)
        mask_id=np.array(np.where(keep)).T;pts=mask_id*dx+mid
        if not len(pts):raise ValueError(name)
        corners=trimesh.bounds.corners(np.array([pts.min(0),pts.max(0)]))
        section=None
        for R in transforms.values():
            if not len(pts):break
            w=corners@R[:3,:3].T+R[:3,3]
            if np.any(w.max(0)<lo-pad) or np.any(w.min(0)>hi+pad):continue
            p=pts@R[:3,:3].T+R[:3,3]
            nearby=np.where(((p>=lo-pad)&(p<=hi+pad)).all(axis=1))[0]
            if not len(nearby):continue
            if section is None:
                # STL items can contain independently closed hardware solids;
                # slicing the proper boolean union handles their intersections.
                gen=mesh(mesh_solids(m))
                ed=grid(lo-pad-2,hi+pad+2,dx);o=np.array([e[0]+dx*.5 for e in ed])
                vv=inside_grid(gen,ed);section=edt(~vv,sampling=dx)-edt(vv,sampling=dx)
            query=(p[nearby]-o)/dx
            v=map_coordinates(section,query.T,order=1,mode='constant',cval=10.)
            blocked=nearby[v<=margin]
            if not len(blocked):continue
            keep[tuple(mask_id[blocked].T)]=False
            kk=np.ones(len(pts),bool);kk[blocked]=False;mask_id=mask_id[kk];pts=pts[kk]
    # Smoothed signed distance produces a watertight solid, then exact bores
    # and flange datums are reapplied against the registered mating planes.
    dist=edt(keep)-edt(~keep);sf=gaussian_filter(dist,.83)
    v,f,_,_=marching_cubes(sf,0)
    extra=trimesh.Trimesh(v*dx+mid,f)
    if extra.volume<0:extra.invert()
    filled=mesh_solids(extra).simplify(.17)
    ports=[pp(j,p['joint'],p['local_port']) for p in rec['ports']]
    tools=[]
    for p in ports:
        n,u,v,c=[p[k] for k in ('normal','u','v','center')]
        # Free mating face inside a local envelope. Keep pads in their unmodified form.
        tools.append(frame_box(c-4*n,[u,v,n],[10.2,10.2,4.02]))
        for h in p['holes']:
            tools.extend([cyl(h-2*n,h+5*n,1.75),cyl(h+3.47*n,h+48*n,3.3)])
    added=filled-md.Manifold.batch_boolean(tools,md.OpType.Add)
    solid=max((s+added).decompose(),key=lambda ss:ss.volume())
    made=plane_seats(solid.simplify(.07),ports)
    assert made.is_volume and len(made.split())==1
    print(name,'mm3',round(orig.volume),round(made.volume),'surfaces',len(made.faces),flush=True)
    made.export(BASE/rec['mesh'])
    return dict(name=name,candidate_volume_mm3=round(made.volume,3),base_volume_mm3=round(orig.volume,3),pitch_mm=dx,
                available_sweep_samples=len(poses),distance_margin_mm=margin)

if __name__=='__main__':
    state=json.loads((BASE/'placement.json').read_text())
    for name in sys.argv[1:] or NAMES:
        dest=BASE/state['links'][name]['mesh']
        it=items_for(state['joints'])
        row=prepare(name,state,it)
        (C/'outputs/validation'/('head_brace_'+name+'.json')).write_text(json.dumps(row,indent=2)+'\n')
