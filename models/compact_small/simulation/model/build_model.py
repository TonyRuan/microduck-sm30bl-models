"""Regenerate the SI MuJoCo robot from the fitted 42.3 cm CAD release.

Run within the complete mechanical project. The exported robot/scene XML and
their mesh assets are standalone. Rebuilding needs numpy, scipy, trimesh and
python-fcl; simulation only needs MuJoCo.
"""
from collections import defaultdict
from functools import lru_cache
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[2]
sys.path.insert(0, str(PROJECT / 'compact_small/tools'))
from gravity import model as mass_items, patches
from reference import OUT, configuration_sha256

ROOT_MM = np.array([0., 0., 180.])
FORCE_LIMIT = .980665
GRAVITY = 9.80665
GAIN_LEG, GAIN_HEAD = 12., 7.
VELOCITY_GAIN_LEG, VELOCITY_GAIN_HEAD = .22, .13
MM = .001


def read(file):
    return json.loads((OUT / file).read_text())


def v(values):
    return ' '.join(f'{float(a):.11g}' for a in values)


def node(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(val) for k,val in attrs.items()})


def quat(rotation):
    return rotation.as_quat()[[3,0,1,2]]


def write_xml(xml, path):
    ET.indent(xml, space='  ')
    ET.ElementTree(xml).write(path, encoding='utf-8', xml_declaration=True)


def body_name(owner):
    return 'torso' if owner is None else owner+'_link'


def rgba(color, a=1.):
    return v([*color, a])


@lru_cache(None)
def local_mesh(rel):
    return trimesh.load_mesh(PROJECT/rel)


def world_mesh(p):
    mesh=local_mesh(p['mesh']).copy()
    mesh.apply_transform(p['matrix'])
    return mesh


def inertias(parts, layout):
    """Use the existing CAD mass budgets and parallel axis theorem in SI units."""
    items=mass_items(parts,layout,servo_g=102.)
    catalog={p['name']:p for p in parts}
    points=defaultdict(list)
    for it in items:
        mass=it.mass_g/1000.
        com=it.com_mm*MM
        if it.name in catalog:
            t=world_mesh(catalog[it.name])
            # Normalize the solid's CAD inertia to the budget mass. Servo case
            # COM is a published-project assumption. Its inertia approximates
            # internal gearing/electronics by case-shaped mass about that COM.
            inertia=t.moment_inertia/t.mass*(MM**2)*mass
        elif it.name=='electronics_allowance':
            sx,sy,sz=np.array([28.,58.,90.])*MM
            inertia=np.diag([sy*sy+sz*sz,sx*sx+sz*sz,sx*sx+sy*sy])*mass/12.
        else:
            # Compact screw/lead budget, with a ~5 mm radius of distribution.
            inertia=np.eye(3)*(.4*mass*.005**2)
        points[it.body].append((mass,com,inertia))
    out={}
    for owner,group in points.items():
        mass=sum(row[0] for row in group)
        center=sum(m*q for m,q,_ in group)/mass
        i=np.zeros((3,3))
        for m,q,inertia in group:
            r=q-center
            i+=inertia+m*(np.dot(r,r)*np.eye(3)-np.outer(r,r))
        principal=np.linalg.eigvalsh(i)
        assert np.all(principal>0) and principal[-1]<=principal[:2].sum()+1e-9
        out[owner]=dict(mass_kg=mass,com_cad_m=center.tolist(),inertia_about_com_kg_m2=i.tolist())
    return out


def split_collision_solid(mesh, steps):
    """Partition solid material into connected cells before convexifying it.

    Cutting each cell before taking the hull preserves bracket openings. All
    output geometry is taken from actual CAD, independently of test poses.
    """
    import manifold3d as md
    solid=md.Manifold(md.Mesh(np.asarray(mesh.vertices,dtype=np.float32),
                              np.asarray(mesh.faces,dtype=np.uint32)))
    if solid.status()!=md.Error.NoError:raise ValueError(solid.status())
    pieces=[solid]
    for i,planes in enumerate(steps):
        axis=np.eye(3)[i]
        for offset in planes:
            result=[]
            for piece in pieces:
                b=piece.bounding_box()
                if b[i]+1e-5<offset<b[i+3]-1e-5:
                    result.extend(p for p in piece.split_by_plane(axis.tolist(),float(offset)) if not p.is_empty())
                else:result.append(piece)
            pieces=result
    def convex_pieces(part,refinement):
        volume=part.volume()
        if volume<.03:return
        pts=part.to_mesh().vert_properties[:,:3]
        hull=trimesh.convex.convex_hull(pts)
        box=np.asarray(part.bounding_box()).reshape(2,3)
        axis=int(np.argmax(box[1]-box[0]))
        if refinement and hull.volume>volume*1.12 and np.max(box[1]-box[0])>2.8:
            plane=float(box.mean(axis=0)[axis])
            for half in part.split_by_plane(np.eye(3)[axis].tolist(),plane):
                for component in half.decompose():
                    yield from convex_pieces(component,refinement-1)
        else:yield hull
    for piece in pieces:
        for part in piece.decompose():
            yield from convex_pieces(part,2)


def main(destination=HERE):
    destination=Path(destination)
    assets=destination/'assets'
    assets.mkdir(parents=True,exist_ok=True)
    parts=read('assembly/parts.json'); layout=read('frame/placement.json')
    joints=layout['joints']
    gravity=read('validation/gravity.json')['scenarios']['A2']['planted_feet_lean']
    stance=read('validation/stance.json')['selected_angle_deg']
    loads=next(p for p in gravity if p['angle_deg']==stance)
    limits=read('validation/上一版与缩小版行程.json')['axes']
    origins={None:ROOT_MM,**{n:np.asarray(j['center']) for n,j in joints.items()}}
    mass=inertias(parts,layout)
    robot=ET.Element('mujoco',model='microduck_sm30bl_A2')
    node(robot,'compiler',angle='radian',meshdir='assets',inertiafromgeom='false',autolimits='true')
    node(robot,'option',timestep='.002',integrator='implicitfast',gravity=f'0 0 -{GRAVITY}',cone='elliptic',iterations=35)
    node(robot,'statistic',center='0 0 .21',extent='.50')
    default=node(robot,'default')
    visual=node(default,'default',**{'class':'art'})
    node(visual,'geom',type='mesh',group=2,contype=0,conaffinity=0,density=0)
    col=node(default,'default',**{'class':'proxy'})
    # Ground 1 vs robot 2. Internal checks are explicit, registered below.
    node(col,'geom',group=3,contype=2,conaffinity=1,condim=4,friction='.75 .0015 .0001',solref='.012 1',solimp='.90 .97 .001',rgba='.1 .55 .8 .35')
    sole=node(default,'default',**{'class':'sole_contact'})
    node(sole,'geom',type='sphere',group=3,contype=2,conaffinity=1,condim=4,friction='.75 .0015 .0001',solref='.008 1',solimp='.92 .98 .001',rgba='.2 .8 .35 .8')
    asset=node(robot,'asset'); world=node(robot,'worldbody'); bodies={}
    root=node(world,'body',name='torso',pos=v(ROOT_MM*MM))
    node(root,'freejoint',name='root')
    bodies[None]=root
    for name,rec in joints.items():
        parent=rec['parent'];b=node(bodies[parent],'body',name=body_name(name),pos=v((origins[name]-origins[parent])*MM))
        bodies[name]=b
        node(b,'joint',name=name,type='hinge',pos='0 0 0',axis=v(rec['axis']),range=v(np.deg2rad(limits[name]['smaller_deg'])),
             damping=.026,armature=.00032,frictionloss=.004,solreflimit='.008 1')
    for owner,entry in mass.items():
        i=np.asarray(entry['inertia_about_com_kg_m2'])
        coords=np.array(entry['com_cad_m'])-origins[owner]*MM
        node(bodies[owner],'inertial',mass=f"{entry['mass_kg']:.12g}",pos=v(coords),
             fullinertia=v([i[0,0],i[1,1],i[2,2],i[0,1],i[0,2],i[1,2]]))
    node(root,'site',name='imu',pos='0 0 .015',size='.003',group=4)
    seen={}; proxy_data=[]; contact_records=[]
    def proxy(owner,name,geometry,shape,**attributes):
        # FCL distances below validate the intended CAD-neutral clear pairs.
        node(bodies[owner],'geom',name=name,type=shape,**{'class':'proxy'},**attributes)
        proxy_data.append((owner,name,geometry))
    def mesh_asset(name,mesh=None,source=None):
        if name in seen:return
        file=assets/(name+'.stl')
        if source is not None:shutil.copyfile(PROJECT/source,file)
        else:mesh.export(file)
        seen[name]=str(file.name)
        node(asset,'mesh',name=name,file=file.name,scale='.001 .001 .001',maxhullvert=96)
    def world_hull(owner,name,mesh):
        # Runtime collision meshes are hulls in body-local coordinates.
        hull=mesh.convex_hull
        local=hull.copy();local.apply_translation(-origins[owner])
        mesh_asset(name,local)
        proxy(owner,name,hull,'mesh',mesh=name)
    for p in parts:
        owner=p['motion']; source=p['mesh']; mid=p['part']
        mesh_asset(mid,source=source)
        t=np.array(p['matrix'])
        node(bodies[owner],'geom',name='vis_'+p['name'],mesh=mid,**{'class':'art'},rgba=rgba(p['color']),
             pos=v((t[:3,3]-origins[owner])*MM),quat=v(quat(Rotation.from_matrix(t[:3,:3]))))
        if mid=='REF_SM30BL_case':
            # Core housing (mount ears omitted from the collision primitive).
            box=trimesh.creation.box(extents=[28.,41.,38.])
            center=np.array([0.,-10.,19.]);box.apply_translation(center);box.apply_transform(t)
            c=t[:3,:3]@center+t[:3,3]
            proxy(owner,'case_'+p['name'].split('__')[0],box,'box',size=v(np.array([14.,20.5,19.])*MM),
                  pos=v((c-origins[owner])*MM),quat=v(quat(Rotation.from_matrix(t[:3,:3]))))
        if p['category'] in ('frame','thigh','tray') or mid=='lower_bill':
            world_hull(owner,'col_'+mid,world_mesh(p))
        if mid.endswith('_foot'):
            # Full-width ground support comes from the measured sole perimeter;
            # the elevated shell hull also collides in trips, tips and falls.
            m=world_mesh(p)
            m=m.slice_plane([0,0,4.],[0,0,1.])
            side=mid.split('_')[0]
            world_hull(owner,side+'_foot_shell',m)
    for pair,owner,label in [(('head_L','head_R'),'head_roll','head'),(('body_L','body_R'),None,'torso')]:
        solid=trimesh.util.concatenate([world_mesh(p) for p in parts if p['part'] in pair])
        world_hull(owner,'col_'+label+'_shell',solid)
    support={}
    for side,points in patches(parts).items():
        owner=side+'_ankle'
        center=points.mean(axis=0)
        node(bodies[owner],'site',name=side+'_sole',type='box',size='.001 .001 .001',group=4,pos=v((np.r_[center,0]-origins[owner])*MM))
        # Pick 12 radial extremal vertices (actual measured sole). The 2-mm
        # round pads touch at z=0; move centers 1 mm inward for an honest inset.
        a=np.linspace(0,2*np.pi,12,endpoint=False)
        dirs=np.c_[np.cos(a),np.sin(a)]
        idx=list(dict.fromkeys(np.argmax(points@dirs.T,axis=0).tolist()))
        sites=[]; radius=2.
        for j,pt in enumerate(points[idx]):
            m=pt+(center-pt)/np.linalg.norm(center-pt)
            z=np.r_[m,radius]
            node(bodies[owner],'geom',name=side+f'_sole_{j:02d}',size=v([radius*MM]),
                 pos=v((z-origins[owner])*MM),**{'class':'sole_contact'})
            sites.append(m.tolist())
        support[side]=dict(cad_support_polygon_mm=points.tolist(),contact_centers_xy_mm=sites,pad_radius_mm=radius)
    # Per-link hulls deliberately fill holes in printed brackets. Explicitly
    # remove neutral/near-neutral overlaps caused by these hulls. Ordinary
    # nearby non-parent pieces remain available for dynamic self-contact.
    import fcl
    def fcl_obj(mesh):
        pts=np.asarray(mesh.vertices,dtype=float)*MM;faces=np.asarray(mesh.faces,dtype=np.int32)
        fc=np.c_[np.full(len(faces),3,dtype=np.int32),faces].ravel()
        return fcl.CollisionObject(fcl.Convex(pts,len(faces),fc))
    objs=[fcl_obj(m) for _,_,m in proxy_data]
    contact=node(robot,'contact')
    adjacency_pairs={frozenset(('col_left_shin','left_foot_shell')),frozenset(('col_right_shin','right_foot_shell'))}
    refine_pair=frozenset(('col_head_pitch_yaw','case_mouth'))
    for i,(a,na,ma) in enumerate(proxy_data):
        for j in range(i):
            b,nb,mb=proxy_data[j]
            if a==b or frozenset((na,nb)) in adjacency_pairs or frozenset((na,nb))==refine_pair:continue
            # Structural hulls overlap adjacent bearings and fasteners in CAD.
            # Non-overlapping parent parts can still strike when joint angles grow.
            d=fcl.distance(objs[i],objs[j],fcl.DistanceRequest(),fcl.DistanceResult())
            if d<.002:continue
            if d>.26:continue
            node(contact,'pair',geom1=na,geom2=nb,condim=3,friction='.5 .5 .001 .0001 .0001',solref='.012 1',solimp='.9 .97 .001')
            contact_records.append([na,nb,round(d,6)])
    # The inner head bracket surrounds the moving mouth drive. A single
    # convex cover fills its gaps and misses the horn/side plate contours.
    # Local convex pieces participate only in these internal self pairs.
    by_name={p['name']:p for p in parts}
    inner=world_mesh(by_name['head_pitch_yaw'])
    cols={}
    def small(owner,label,solid):
        name='local_'+label
        cols[name]=(owner,solid)
        return name
    bracket=[]
    for i,g in enumerate(split_collision_solid(inner,[np.arange(11,59,7),np.arange(-10,27,7),np.arange(327,400,7)])):
        if g.bounds[1,1]<-7 or g.bounds[1,2]<325 or g.bounds[0,2]>398:continue
        bracket.append(small('head_pitch',f'bracket_{i:03d}',g))
    moving=[]
    for k,planes in [('REF_SM30BL_case',[[],[],[29.05,32.85,37.8,40.0]]),('REF_SM30BL_horn',[[],[],[44.4]]),('F03_drive_cheek',[[],[11.],[50.4]])]:
        p=by_name['mouth__'+k]
        maker=split_collision_solid(local_mesh(p['mesh']),planes)
        for j,g in enumerate(maker):
            g.apply_transform(np.asarray(p['matrix']))
            moving.append(small(p['motion'],f'mouth_{k}_{j:02d}',g))
    # Conservative reachability cull for these subpieces. Cover the actual
    # relative hinge intervals with 2-degree cells. A point at radius R from
    # an axis moves at most 2*R*sin(delta/2) from a cell-centre pose. Sum
    # bounds along the articulated chain; using link lengths plus the distal
    # bounding radius also covers every intervening joint orientation.
    def grid(joint):
        low,high=limits[joint]['smaller_deg']
        edges=np.linspace(low-1,high+1,int(np.ceil((high-low+2)/2))+1)
        return (edges[:-1]+edges[1:])/2,np.deg2rad((edges[1]-edges[0])/2)
    def rotations(joint,angles):
        axis=np.array(joints[joint]['axis']);center=origins[joint]
        rr=Rotation.from_rotvec(np.deg2rad(angles)[:,None]*axis).as_matrix()
        mats=np.tile(np.eye(4),(len(angles),1,1))
        mats[:,:3,:3]=rr;mats[:,:3,3]=center-(rr@center)
        return mats
    sweep={}
    for owner in ['head_roll','mouth']:
        chain=['head_yaw','head_roll']+(['mouth'] if owner=='mouth' else [])
        samples=np.array(np.meshgrid(*(grid(x)[0] for x in chain),indexing='ij')).reshape(len(chain),-1)
        transforms=np.tile(np.eye(4),(samples.shape[1],1,1))
        for joint,angleset in zip(chain,samples):
            transforms=transforms@rotations(joint,angleset)
        sweep[owner]=(chain,transforms)
    swept={}
    for j in moving:
        owner,g=cols[j];chain,trans=sweep[owner]
        corners=trimesh.bounds.corners(g.bounds)
        radius=np.max(np.linalg.norm(corners-origins[chain[-1]],axis=1))
        padding=.1
        for k in reversed(range(len(chain))):
            padding+=2*radius*np.sin(grid(chain[k])[1]/2)
            if k:radius+=np.linalg.norm(origins[chain[k]]-origins[chain[k-1]])
        all_pts=np.einsum('nij,kj->nki',trans[:,:3,:3],corners)+trans[:,None,:3,3]
        swept[j]=(all_pts.min(axis=1)-padding,all_pts.max(axis=1)+padding)
    objs2={n:fcl_obj(g) for n,(_,g) in cols.items()}
    local_pairs=[]
    used=set()
    for i in bracket:
        lo,hi=cols[i][1].bounds
        for j in moving:
            lower,upper=swept[j]
            if not np.any(np.all(lower<=hi,axis=1)&np.all(upper>=lo,axis=1)):continue
            distance=fcl.distance(objs2[i],objs2[j],fcl.DistanceRequest(),fcl.DistanceResult())
            if distance>.00008:
                local_pairs.append((i,j,round(distance,6)));used.update((i,j))
    for n in sorted(used):
        own,g=cols[n]
        local=g.copy();local.apply_translation(-origins[own]);mesh_asset(n,local)
        node(bodies[own],'geom',name=n,type='mesh',mesh=n,contype=0,conaffinity=0,group=3,rgba='.9 .5 .1 .4')
    for i,j,distance in local_pairs:
        node(contact,'pair',geom1=i,geom2=j,condim=3,friction='.5 .5 .001 .0001 .0001',solref='.012 1',solimp='.9 .97 .001')
        contact_records.append([i,j,distance])
    sensors=node(robot,'sensor')
    node(sensors,'framequat',name='imu_quat',objtype='site',objname='imu')
    node(sensors,'gyro',name='imu_gyro',site='imu');node(sensors,'accelerometer',name='imu_accel',site='imu')
    node(sensors,'velocimeter',name='imu_vel',site='imu')
    actuators=node(robot,'actuator')
    angles=dict.fromkeys(joints,0.);angles['left_ankle']=np.deg2rad(stance);angles['right_ankle']=-np.deg2rad(stance)
    drive={};ctrl=[]
    for name,rec in joints.items():
        leg=name.startswith(('left_','right_'))
        kp=GAIN_LEG if leg else GAIN_HEAD;kv=VELOCITY_GAIN_LEG if leg else VELOCITY_GAIN_HEAD
        lim=np.deg2rad(limits[name]['smaller_deg'])
        # Physical hard stops constrain joint motion. The control interval
        # includes one rated-torque equivalent offset to preload at an endpoint.
        bounds=lim+np.array([-1.,1.])*FORCE_LIMIT/kp
        node(actuators,'position',name=name,joint=name,kp=kp,kv=kv,forcerange=v([-FORCE_LIMIT,FORCE_LIMIT]),ctrlrange=v(bounds))
        ctrl.append(angles[name]+loads['hold_Nm'][name]/kp)
        drive[name]=dict(cad_parent=rec['parent'],cad_drive_sign=rec['drive_sign'],axis_CAD=rec['axis'],anchor_CAD_mm=rec['center'],joint_range_deg=limits[name]['smaller_deg'],
            stand_deg=np.rad2deg(angles[name]),ctrl_stand_rad=ctrl[-1],ctrlrange_rad=bounds.tolist(),kp_Nm_per_rad=kp,kv_Nms_per_rad=kv,force_cap_Nm=FORCE_LIMIT)
    pivot=origins['left_ankle']*MM
    rot=Rotation.from_euler('y',-stance,degrees=True)
    xyz=pivot+rot.apply(ROOT_MM*MM-pivot)
    key=node(robot,'keyframe')
    node(key,'key',name='stand',qpos=v([*xyz,*quat(rot),*angles.values()]),ctrl=v(ctrl))
    write_xml(robot,destination/'robot.xml')
    scene=ET.Element('mujoco',model='microduck_sm30bl_floor')
    node(scene,'include',file='robot.xml')
    a=node(scene,'asset')
    node(a,'texture',type='2d',name='tiles',builtin='checker',rgb1='.23 .29 .30',rgb2='.35 .40 .38',width='256',height='256')
    node(a,'material',name='floor_mat',texture='tiles',texrepeat='8 8',texuniform='true',reflectance='.05')
    w=node(scene,'worldbody')
    node(w,'geom',name='ground',type='plane',size='0 0 .02',material='floor_mat',contype=1,conaffinity=2,condim=4,
         friction='.75 .0015 .0001',solref='.008 1',solimp='.92 .98 .001')
    node(w,'light',name='key_light',pos='.45 -.65 1.6',dir='-.25 .30 -1',diffuse='.9 .9 .9')
    node(w,'light',name='fill_light',pos='-.4 .6 .8',dir='.2 -.4 -.8',diffuse='.45 .45 .45',castshadow='false')
    node(w,'camera',name='overview',mode='targetbody',target='torso',pos='.60 -.69 .42',fovy='38')
    write_xml(scene,destination/'scene.xml')
    report=dict(cad_configuration_sha256=configuration_sha256(parts),cad_part_visual_count=len(parts),
        model='SM30BL-C001 A/2 nominal at 12V',units='m, kg, rad, s, N, Nm',joint_order=list(joints),
        total_mass_kg=sum(r['mass_kg'] for r in mass.values()),rigid_bodies={body_name(k):r for k,r in mass.items()},joints=drive,
        neutral_root_cad_mm=ROOT_MM.tolist(),model_a2_servo_mass_g=102,payload_g=250,unmodelled_hardware_per_servo_g=14,
        inertia_method='Closed CAD solids integrated at uniform inferred density with measured nominal mass overrides. Each servo uses its CAD case-shaped inertia about the assigned COM. Trunk electronics box 28x58x90 mm. Each screw/lead allowance uses compact spherical distribution of radius 5 mm. Shift and combine using parallel-axis theorem.',
        servo_transmission='Direct shaft; no independent passive DOF at idler. Pitch/roll/yaw/mouth signs follow CAD. PD gains, damping, friction and armature are assumed. A2 rated force limit 0.980665 Nm; no electronic, bandwidth, backlash, torque-speed, impact, thermal or flex model.',
        keyframe=dict(name='stand',body_lean_deg=stance,expected_com_world_m=(np.array(loads['com_mm'])*MM).tolist(),ctrl_preload='CAD double-support gravity torques divided by model Kp and added to physical joint positions.'),
        sole=support,collision_model=dict(proxy_count=len(proxy_data),explicit_self_pairs=contact_records,
        description='Robot hulls and core servo boxes vs plane, plus explicit self pairs with neutral convex clearance between 2 and 260 mm. Own shin/foot coupling is handled by the CAD-derived ankle range stop. Internal mouth case, horn and cheek vs head bracket use local connected convex subpieces with >=0.08 mm neutral clearance and conservative interval reachability screening. Concave internal assembly surfaces, wire strain and fastening compliance omitted. Foot solids clipped above z=4 mm, and twelve nominal circular-sole sample directions support each CAD sole.'),
        motor_datasheet=dict(version='SM-30BL-C001 A/2',reference_voltage_V=12,no_load_60deg_s=.137,no_load_speed_rad_s=float(np.deg2rad(60)/.137),no_load_speed_tolerance_percent=10,rated_torque_kgf_cm=10,short_stall_torque_kgf_cm=30),
        control_notes='Actuators accept position targets in radians with per-axis torque clamp; raw MJCF provides no command slew limit. Bundled training environment defaults to 120 deg/s (2.0944 rad/s) target slew, a software choice separate from unloaded shaft speed.',
        servo_sources=['https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/','https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391773557722774916658958.pdf'],
        source_model='https://github.com/pollen-robotics/microduck_rl/tree/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck')
    (destination/'parameters.json').write_text(json.dumps(report,indent=2)+'\n')
    print('Export',len(parts),'visuals',len(seen),'unique assets',len(contact_records),'self pairs',report['total_mass_kg'],'kg',flush=True)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,default=HERE)
    main(parser.parse_args().output)
