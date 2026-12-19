"""Cut genuinely separated running surfaces into each locally thickened pelvis link."""
from pathlib import Path
from itertools import product
import sys,os
import numpy as np
from scipy.ndimage import gaussian_filter,distance_transform_edt
from skimage.measure import marching_cubes
import trimesh
import manifold3d as md

from verify import items_for,mesh_solids,motion_maps
from layout import ROOT,OUT,read,dump
from bridges import mesh,pp,cyl
from voxel import inside_grid
from reinforce_hip import plane_seats

def occupancy(m,h):
    # The source is sampled more finely than the negative volume. Include
    # samples on every triangle to retain small sealed hardware and thin lips.
    origin=np.floor(m.bounds[0]/h)*h
    count=np.maximum(2,np.ceil((m.bounds[1]-origin)/h).astype(int)+1)
    edges=[origin[i]+np.arange(n+1)*h for i,n in enumerate(count)]
    grid=inside_grid(m,edges);interior=origin+(np.argwhere(grid)+.5)*h
    surface=m.voxelized(h).points
    return np.vstack([interior,surface,m.vertices])

def build(side,st,items,include_neighbors=False,trunk_only=False,stock=None,negative_input=None):
    sy=1 if side=='left' else -1;name=side+'_yaw_roll';my=st['links'][name]['motion'];row=st['links'][name]
    path=OUT/row['mesh'];m=trimesh.load_mesh(stock or path);raw=mesh_solids(m);bounds=m.bounds
    data={p['name']:p for p in items};j=st['joints']
    hip=side+'_hip_yaw';roll=side+'_hip_roll'
    # Include own opposite fork, drive case, protruding screw envelopes and the
    # regulated swept volumes of adjacent skin/trunk. Nominal mating pads are
    # reserved explicitly at the end of the process.
    selected=[side+'_hip_roll/F02_moving_fork',side+'_hip_roll/moving_hardware',side+'_hip_roll/moving_port_heads',
              hip+'/F01_fixed_saddle',hip+'/REF_SM30BL_case',hip+'/fixed_hardware',hip+'/rear_plugs',hip+'/fixed_negative_port_heads',hip+'/fixed_positive_port_heads',
              'skin/body_'+('L' if side=='left' else 'R'),'trunk', side+'_roll_pitch'] 
    if include_neighbors:
        selected+=['right_yaw_roll' if side=='left' else 'left_yaw_roll']
    if trunk_only:
        selected=['trunk']
    limits=read(ROOT/'compact/outputs/frame/motion-check.json')['isolated']
    maxroll=[limits[roll][str(s)]['last_clear_test_deg'] for s in (-1,1)]
    maxyaw=[limits[hip][str(s)]['last_clear_test_deg'] for s in (-1,1)]
    angles=[{}]+[{hip:a} for a in np.arange(maxyaw[0]-.25,maxyaw[1]+.26,.5)]+[{roll:a} for a in np.arange(maxroll[0]-.25,maxroll[1]+.26,.5)]
    pitch=.60
    if negative_input is not None:
        frozen=np.load(negative_input)
        approx=trimesh.Trimesh(vertices=frozen['vertices'],faces=frozen['faces'],process=True)
    else:
        lo=bounds[0]-4;hi=bounds[1]+4;dim=np.ceil((hi-lo)/pitch).astype(int)+2
        volume=np.zeros(dim,dtype=bool)
        for key in selected:
            if key not in data:continue
            item=data[key];cloud=occupancy(item['raw'],.48)
            seen=set()
            for a in angles:
                moves=motion_maps(j,a);t=np.linalg.inv(moves[my])@moves[item['motion']]
                tok=tuple(t[:3].round(7).ravel())
                if tok in seen:continue
                seen.add(tok)
                xyz=cloud@t[:3,:3].T+t[:3,3]
                ix=np.rint((xyz-lo)/pitch).astype(np.int32)
                ix=ix[((ix>0)&(ix<dim-1)).all(1)]
                volume[tuple(ix.T)]=True
            print(name,key,len(seen),flush=True)
        # Advancing 1 mm from the voxel centres provides enough reserve at the
        # sampling boundaries for the local one-degree rigid-body rotation.
        field=gaussian_filter(distance_transform_edt(~volume,sampling=pitch).astype('float32'),sigma=.45)
        contents=(1.18-field);contents[[0,-1],:,:]=-1;contents[:,[0,-1],:]=-1;contents[:,:,[0,-1]]=-1
        vertices,faces,_,_=marching_cubes(contents,0,spacing=(pitch,)*3,allow_degenerate=False)
        approx=trimesh.Trimesh(vertices=vertices+lo,faces=faces,process=True)
        if approx.volume<0:approx.invert()
        prefix='mds-trunk-negative-' if trunk_only else 'mds-hip-negative-'
        tmp=Path('/tmp')/(prefix+side+'.npz')
        np.savez_compressed(tmp, vertices=approx.vertices, faces=approx.faces)
    if os.getenv('MICRODUCK_CACHE_SWEEP_ONLY'):
        return
    keep=mesh_solids(approx);cut=raw-keep
    ports=[pp(j,q['joint'],q['local_port']) for q in row['ports']]
    pcs=sorted(cut.decompose(),key=lambda t:-t.volume());s=pcs[0].simplify(.038)
    # Exact φ3.4 bores and a straight tool access beyond each M3 button head.
    drills=[]
    for p in ports:
        n=p['normal']
        for h in p['holes']:drills.extend([cyl(h-n,h+n*6,1.70,48),cyl(h+n*3.445,h+n*39,3.05,48)])
    machined=max((s-md.Manifold.batch_boolean(drills,md.OpType.Add)).decompose(),key=lambda q:q.volume())
    accepted=None
    for tol in [0.,.015,.045,.075]:
        smooth=machined.simplify(tol) if tol else machined
        s0=max(smooth.decompose(),key=lambda x:x.volume())
        # Mill every nominal face to the registered plane instead of displacing
        # isolated coincident vertices in a crowded scanned boundary.
        candidate=mesh(s0)
        candidate.update_faces(candidate.nondegenerate_faces(height=1e-9));candidate.remove_unreferenced_vertices()
        trial=sorted(candidate.split(only_watertight=False),key=lambda x:-abs(x.volume))[0]
        if not trial.is_watertight:trimesh.repair.fill_holes(trial)
        if not trial.is_winding_consistent:trimesh.repair.fix_winding(trial)
        if trial.is_volume and len(trial.split())==1:
            accepted=trial;break
    if accepted is None:
        raise ValueError(side+' hip tessellation')
    result=accepted
    temporary=path.with_suffix('.partial.stl')
    result.export(temporary)
    temporary.replace(path)
    print('done',name,raw.volume(),result.volume,len(result.faces),flush=True)
    prefix='hip-trunk-fit-' if trunk_only else 'hip-fit-'
    dump(OUT/(prefix+side+'.json'),dict(source_cell_mm=.48,clearance_sampling_cell_mm=pitch,isosurface_level_mm=1.18,
        yaw_range=maxyaw,roll_range=maxroll,step_degrees=.5,before_cm3=round(raw.volume()/1000,4),after_cm3=round(result.volume/1000,4),
        removed_fragments_mm3=[round(t.volume(),3) for t in pcs[1:] if t.volume()>1]))
if __name__=='__main__':
    st=read(OUT/'placement.json');items=items_for(st['joints'])
    import argparse
    arg=argparse.ArgumentParser()
    arg.add_argument('--trunk-only',action='store_true')
    arg.add_argument('sides',nargs='*')
    args=arg.parse_args()
    for side in args.sides or ['left','right']:
        build(side,st,items,trunk_only=args.trunk_only)
