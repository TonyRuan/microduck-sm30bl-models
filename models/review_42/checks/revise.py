"""Local machining allowances and screw access for the 42.3 cm prototype, in mm."""
import json,sys
from pathlib import Path
import numpy as np
import trimesh as tm
import manifold3d as md
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.spatial.transform import Rotation
from skimage.measure import marching_cubes

CHECKS=Path(__file__).resolve().parent
ROOT=CHECKS.parents[1]
C=ROOT/'compact_small'; W=C/'walking'
REV=CHECKS.parent/'revisions'
REV.mkdir(exist_ok=True);(REV/'print').mkdir(exist_ok=True)
parts=json.loads((W/'cad_guard/geometry.json').read_text())
names={c['name']:i for i,c in enumerate(parts['components'])}
geom=np.load(W/'cad_guard/triangles.npz')
joints=parts['joints']
frames=json.loads((C/'outputs/frame/placement.json').read_text())['links']
rotations=json.loads((C/'outputs/frame/print/orientation.json').read_text())
orientations=json.loads((C/'outputs/skin/print/orientations.json').read_text())
limits=json.loads((W/'model/parameters.json').read_text())['joints']

def body(t):
    x=md.Manifold(md.Mesh64(np.array(t.vertices,dtype=float),np.array(t.faces,dtype=np.uint64)))
    assert x.status()==md.Error.NoError,x.status()
    return x

def mesh(x):
    v=x.to_mesh64()
    return tm.Trimesh(v.vert_properties,v.tri_verts)

def get(name):
    i=names[name]
    return tm.Trimesh(geom['v'+str(i)],geom['f'+str(i)])

def sample_skin(obs,pitch):
    # Longest-edge bisection avoids the pathological memory cost of
    # subdividing slender, long triangles along *both* dimensions.
    xyz=[np.asarray(obs.vertices)]
    for batch in np.array_split(obs.triangles,32):
        while len(batch):
            e=np.sum((np.roll(batch,-1,axis=1)-batch)**2,axis=2)
            idx,=np.where(e.max(axis=1)>(.88*pitch)**2)
            if not len(idx):break
            j=np.argmax(e[idx],axis=1)
            a,b,c=(batch[idx,(j+k)%3] for k in range(3))
            mid=(a+b)*.5
            xyz.append(mid)
            batch=np.concatenate([np.stack((a,mid,c),axis=1),np.stack((mid,b,c),axis=1)])
    arr=np.concatenate(xyz)
    return np.unique(np.rint(arr/pitch).astype(np.int32),axis=0)*pitch

def sweep(target, moving, axis, limits_deg, allowance, pitch=.27):
    # All obstacles use the same relative hinge. Only reconstruct the tool
    # near the stock. Dense surface sampling avoids filling a screw access hole.
    j=joints[axis]
    origin=np.array(j['center'])
    points=[]
    for name in moving:
        obs=get(name)
        if name=='trunk':
            path=CHECKS/'trunk_probes.npy'
            if not path.exists():np.save(path,sample_skin(obs,pitch))
            points.append(np.load(path))
        else:points.extend([obs.voxelized(pitch,method='subdivide',edge_factor=1.35).points,obs.vertices])
    points=np.concatenate(points)
    heights=points-origin
    a=np.array(j['axis'])
    low,high=limits_deg
    extent=(np.min(points,axis=0),np.max(points,axis=0))
    arc=np.linspace(low,high,1+int(np.ceil((high-low)/.65)))
    # Conservative sphere around all possible rotated points for bounds.
    radius=np.linalg.norm(np.cross(heights,a),axis=1).max()
    spread=min(2.,np.deg2rad(max(abs(low),abs(high))))*radius
    bounds=target.bounds
    start=np.floor((np.maximum(bounds[0],extent[0]-spread)-3.)/pitch)*pitch
    stop=np.minimum(bounds[1],extent[1]+spread)+3.
    n=np.ceil((stop-start)/pitch).astype(int)+2
    heights=heights[(((points+spread)>start)&((points-spread)<stop)).all(1)]
    block=np.zeros(n,bool)
    for angle in arc:
        R=Rotation.from_rotvec(a*np.deg2rad(angle)).as_matrix()
        coords=np.rint((heights@R.T+(origin-start))/pitch).astype(int)
        valid=coords[((coords>=1)&(coords<n-1)).all(1)]
        block[tuple(valid.T)]=True
    loc=np.argwhere(block)
    pad=int(allowance/pitch)+4
    corner=np.maximum(loc.min(0)-pad,0);top=loc.max(0)+pad+1
    block=block[tuple(slice(u,v) for u,v in zip(corner,top))]
    xyz=start+corner*pitch
    field=allowance-gaussian_filter(distance_transform_edt(~block).astype(np.float32)*pitch,sigma=.55)
    field[[0,-1],:,:]=-1;field[:,[0,-1],:]=-1;field[:,:,[0,-1]]=-1
    v,f,_,_=marching_cubes(field,0,spacing=(pitch,)*3,allow_degenerate=False)
    t=tm.Trimesh(v+xyz,f)
    if t.volume<0:t.invert()
    return body(t).simplify(.025)

def fit(name):
    path=W/'model/assets'/f'{name}.stl'
    if name=='head_carrier':
        path=REV/'head_carrier_before_relief.stl'
        if not path.exists():path.write_bytes((REV/'head_carrier.stl').read_bytes())
    t=tm.load_mesh(path); obj=body(t)
    print('start',name,len(t.faces),flush=True)
    spec=[]
    if name=='trunk':
        for s in ['left','right']:
            yaw=s+'_hip_yaw'
            spec.append(([s+'_hip_roll/REF_SM30BL_case'],yaw,limits[yaw]['joint_range_deg'],.97,.29))
    elif name.endswith('_yaw_roll'):
        side=name.split('_')[0]
        roll=side+'_hip_roll'
        # Keep stock on the clamping side. Make the pocket accessible from
        # the module side with clearance for the fork and preloaded M3 nuts.
        upper=side=='left'
        tool=md.Manifold.cube((27.2,42.,57.9)).translate((-8.741052,7.50 if upper else -49.50,177.8))
        obj=obj-tool
        spec.append(([roll+'/REF_SM30BL_horn'],roll,limits[roll]['joint_range_deg'],.90,.21))
    elif name.endswith('_roll_pitch'):
        side=name.split('_')[0]
        pitch=side+'_hip_pitch';roll=side+'_hip_roll'
        spec.append(([pitch+'/'+k for k in ('REF_SM30BL_case','fixed_hardware','F01_fixed_saddle')],pitch,
                     [-20,30] if side=='left' else [-30,20],.88,.25))
        lo,hi=limits[roll]['joint_range_deg']
        spec.append(([roll+'/F01_fixed_saddle'],roll,[-hi,-lo],.84,.25))
    elif name=='head_carrier':
        spec.append((['head_roll/REF_SM30BL_horn'],'head_roll',[-11,8],.78,.225))
    elif name=='lower_bill':
        spec.append((['skin/head_L','skin/head_R'],'mouth',[-.6,.15],.68,.28))
    for group in spec:
        tool=sweep(t,*group)
        obj=obj-tool
    parts=sorted(obj.decompose(),key=lambda x:-x.volume())
    for tol in [.005,.012,.025,.04,.055]:
        cut=parts[0].simplify(tol)
        m=mesh(cut)
        m.update_faces(m.nondegenerate_faces(height=1e-7))
        m.remove_unreferenced_vertices()
        m = max(m.split(only_watertight=False),key=lambda x:abs(x.volume))
        if not m.is_watertight:tm.repair.fill_holes(m)
        if not m.is_winding_consistent:tm.repair.fix_winding(m)
        if m.is_volume and m.body_count==1:
            m.export(REV/f'{name}.stl')
            audit=tm.load_mesh(REV/f'{name}.stl')
            if audit.is_volume and audit.body_count==1:
                break
        print(name,tol,m.is_volume,m.body_count,len(m.faces),flush=True)
    assert m.is_volume and m.body_count==1,(name,m.is_volume,m.body_count)
    if name=='lower_bill':mat=np.array(next(x['world_to_print'] for x in orientations if x['part']==name))
    else:mat=np.array(rotations[name]['local_to_print'])
    m.export(REV/f'{name}.stl')
    roundtrip=tm.load_mesh(REV/f'{name}.stl')
    assert roundtrip.is_volume and roundtrip.body_count==1,(name,'roundtrip')
    pr=roundtrip.copy().apply_transform(mat)
    delta=-pr.bounds[0];pr.apply_translation(delta);mat[:3,3]+=delta
    pr.export(REV/'print'/f'{name}.stl')
    new=tm.load_mesh(REV/'print'/f'{name}.stl')
    assert new.is_volume and new.body_count==1,(name,'print')
    cfg=dict(name=name,sweeps=spec,stock_volume_mm3=t.volume,new_volume_mm3=roundtrip.volume,
             reduction_percent=100*(1.-roundtrip.volume/t.volume),removed_islands_mm3=[p.volume() for p in parts[1:] if abs(p.volume())>.01],local_to_print=mat.tolist())
    (REV/f'{name}.json').write_text(json.dumps(cfg,indent=2)+'\n')
    print('finish',name,round(cfg['reduction_percent'],3),cfg['removed_islands_mm3'][:5],flush=True)

if __name__=='__main__':
    for name in sys.argv[1:]:fit(name)
