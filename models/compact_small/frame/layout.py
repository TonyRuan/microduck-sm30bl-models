"""Place the longer Feetech housing along each original servo envelope; millimeters."""
from pathlib import Path
import json,itertools
import numpy as np
import trimesh
from functools import lru_cache
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'compact_small/outputs/frame'
SCALE=1.6
SHIFT_Z=106.52664
SOURCE=ROOT/'sources/microduck'
def read(path): return json.loads(path.read_text())
def dump(path,data): path.write_text(json.dumps(data,indent=2)+'\n')
OFFICIAL=read(SOURCE/'neutral-geometry.json')['joints']
# Conservative boxes for packaging. Final tests use detailed meshes.
boxes=np.array([
    [[-14,-30,0],[14,10,39.3]], [[-10,-37,26],[10,17,33]],
    [[-17,-35,15],[17,-28,30]], [[-17,10,22],[17,17,30]],
    [[-17,-17,8],[-14,-3,26]], [[14,-17,8],[17,-3,26]],
    [[-16,-3,-5],[16,3,0]], [[-10,-10,-5],[10,10,0]],
    [[-10,-9,45],[10,20.5,49.4]], [[-10,-9,-8],[10,20.5,-5]],
    [[-9,17.5,-8],[9,20.5,49.4]],
    [[-12,-23,-12],[-7,-12,1]],[[7,-23,-12],[12,-12,1]],
])
def rotation(z,y):
    return np.column_stack((np.cross(y,z),y,z))
def q(v): return np.array(v).round(4)
def transform_box(m,boxes):
    mid=boxes.mean(axis=1)@m[:3,:3].T+m[:3,3];size=(boxes[:,1]-boxes[:,0])@abs(m[:3,:3]).T
    return np.stack((mid-size/2,mid+size/2),axis=1)
def world(p,scale): return (np.array(p)+[0,0,SHIFT_Z])*scale
def reference_arrangement(scale,opts=None):
    opts=opts or {}
    links={o['child']:o['joint'] for o in OFFICIAL}
    result={}
    for j in OFFICIAL:
        key=j['joint'];parent=links.get(j['parent'])
        ancestor=parent if j['servo_body']==j['parent'] else key
        fixed=ancestor; moving=(key if fixed==parent else parent)
        axis=np.array(j['axis'])
        orig=np.array(j['position'])
        motor=np.array(j['servo_matrix'])
        pts=trimesh.transform_points(trimesh.load_mesh(SOURCE/'assets'/(j['servo_mesh']+'.stl')).vertices*1000,motor)
        axialcenter=(pts.max(axis=0)+pts.min(axis=0))/2
        center=world(orig+axis*(axis@(axialcenter-orig)),scale)
        z=q(-motor[:3,0]);z=np.rint(z).astype(float)
        y=np.rint(motor[:3,2]).astype(float)
        turn,slide,flip=opts.get(key,(0,0,1))
        z*=flip
        # Turn is around the drive shaft. Slide only along the original axis line.
        angle=np.pi*turn/2
        y=np.cos(angle)*y+np.sin(angle)*np.cross(z,y)
        y[np.abs(y)<1e-8]=0
        delta = np.array({'left_hip_yaw':[-6,0,0],'right_hip_yaw':[-6,0,0],
                          'head_yaw':[0,-7,0]}.get(key,[0,0,0]),dtype=float)
        center+=z*slide+delta
        rot=rotation(z,y);mat=np.eye(4);mat[:3,:3]=rot;mat[:3,3]=center-20*z
        result[key]=dict(parent=parent,fixed_motion=fixed,moving_motion=moving,center=(world(orig,scale)+delta).tolist(),axis_offset_mm=delta.tolist(),axis=axis.tolist(),matrix=mat.tolist(),original_range_deg=j['range_deg'],drive_sign=float((1 if fixed==parent else -1)*(axis@z)),servo_z20=center.tolist())
    return result
def create(scale=SCALE,opts=None):
    # Relocate each rigid actuator using millimetres. Keep the close four-motor
    # head assembly at its previously tested internal spacing and recover the
    # overall length from exposed segment spans. Both legs mirror the shifts.
    if scale!=SCALE:
        raise ValueError("This refit is specific to the 1.60 scale shell")
    joints=reference_arrangement(1.8,opts)
    positions={j['joint']:world(j['position'],scale) for j in OFFICIAL}
    for name,part in joints.items():
        side=1 if name.startswith('left_') else -1
        if 'hip' in name:
            delta=np.array([-2., -7.*side if 'hip_pitch' in name else 0., -19.])
        elif 'knee' in name:
            delta=np.array([-3.,-7.*side,-10.])
        elif 'ankle' in name:
            delta=np.array([6.,-9.*side,-5.])
        elif name=='neck_pitch':
            delta=np.array([4.,0.,-32.])
        else:
            delta=np.array([-4.,0.,-39.])
        mat=np.array(part['matrix']);mat[:3,3]+=delta
        part['matrix']=mat.tolist()
        for key in ('center','servo_z20'):
            part[key]=(np.array(part[key])+delta).tolist()
        part['axis_offset_mm']=(np.array(part['center'])-positions[name]).tolist()
    return joints

def clash(A,B,margin=0):
    a,b=A[:,None],B[None,:];v=np.min(np.stack(np.broadcast_arrays(a[:,:,1],b[:,:,1])),axis=0)-np.maximum(a[:,:,0],b[:,:,0])+margin
    return np.prod(np.maximum(v,0),axis=2).sum()
def conflicts(j,margin=0):
    bs={k:transform_box(np.array(v['matrix']),boxes) for k,v in j.items()}
    return [(a,b,round(clash(bs[a],bs[b],margin),1)) for a,b in itertools.combinations(j,2) if clash(bs[a],bs[b],margin)>.05]
if __name__=='__main__':
    j=create();print(conflicts(j,.5))
    for n,v in j.items():
        print(n,'case:',v['fixed_motion'],'output:',v['moving_motion'],'center',q(v['servo_z20']),'y+',np.array(v['matrix'])[:3,1])

OPTIONS={'mouth':(1.85,-2,-1),'head_yaw':(.66,22,-1),'head_roll':(0,-3,1),'left_hip_roll':(-.13,0,1),'right_hip_roll':(.13,0,1),
         'left_hip_yaw':(1,-12,1),'right_hip_yaw':(-1,-12,1),
         **{n:(0,3,1) for n in ('left_hip_pitch','right_hip_pitch','left_knee','right_knee')}}
def port_record(joints,name,kind):
    j=joints[name];mat=np.array(j['matrix'])
    if kind=='moving':
        o,n,u,v,us=(0,24,17),(0,1,0),(1,0,0),(0,0,1),5.
    else:
        sign=1 if kind=='fixed+' else -1
        o,n,u,v,us=(sign*19.5,-10,17),(sign,0,0),(0,1,0),(0,0,1),6.
    center=(mat@[*o,1])[:3]; n,u,v=[mat[:3,:3]@i for i in [n,u,v]]
    holes=[(center+a*u+b*v).tolist() for a,b in itertools.product((-us,us),(-6,6))]
    return dict(joint=name,local_port=kind,center=center.tolist(),normal=n.tolist(),u=u.tolist(),v=v.tolist(),holes=holes,
                motion=j['moving_motion' if kind=='moving' else 'fixed_motion'])
SKIN_PORTS={'torso_left':('left_hip_yaw','fixed+'),'torso_right':('right_hip_yaw','fixed-'),
            'head_a':('head_roll','fixed-'),'head_b':('mouth','fixed-'),
            'left_foot':('left_ankle','moving'),'right_foot':('right_ankle','moving'),'beak':('mouth','moving')}
def publish():
    j=create(SCALE,OPTIONS)
    out=dict(units='mm',scale=SCALE,official_trunk_shift_before_scaling=[0,0,SHIFT_Z],joints=j,
             skin_ports={k:port_record(j,*p) for k,p in SKIN_PORTS.items()})
    dump(OUT/'placement.json',out);return out
if __name__=='__main__':publish()
