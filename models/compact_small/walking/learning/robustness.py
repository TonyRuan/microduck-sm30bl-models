"""Validate a closed-loop walking policy with held-out starts, friction and a lateral impulse."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

from policy import WavePolicy

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from verify_walk import sole_vertices, swing_events


def run(model,params,seconds,case,guard=None):
    d=mj.MjData(model)
    original_limits=model.actuator_forcerange.copy()
    torque_scale=case.get('torque_scale',1.)
    speed_curve=case.get('speed_curve',False)
    rated=.980665*torque_scale
    stall=3*rated
    no_load=np.deg2rad(60.)/.137
    dofs=model.jnt_dofadr[model.actuator_trnid[:,0]]
    model.actuator_forcerange[:]=[-rated,rated]
    mj.mj_resetDataKeyframe(model,d,model.key('stand').id)
    d.qvel[:2]=case['velocity']
    mj.mj_forward(model,d)
    policy=WavePolicy(model,params);policy.reset(d)
    feet=[sole_vertices(model,s) for s in ('left','right')]
    sites=[model.site(s+'_sole').id for s in ('left','right')]
    geom_to_side={i:s for s,n in enumerate(('left','right')) for i in range(model.ngeom)
                  if model.geom(i).name.startswith(n+'_sole_') or model.geom(i).name==n+'_foot_shell'}
    floor=model.geom('ground').id;start=d.subtree_com[policy.torso].copy()
    initial=d.xmat[policy.torso].reshape(3,3)[:,2].copy()
    steps=round(seconds/.02)
    loads=[];xyz=[];zmin=[];tilts=[];slips=[];lateral=[];grounds=[];yaws=[];peaks=[]
    checks=0; collisions=0;bad=None; impulse=0.
    for i in range(steps):
        force=case['push'] if 4.00-1e-7<=d.time<4.12-1e-7 else 0.
        d.xfrc_applied[policy.torso,1]=force
        impulse+=force*.02
        d.ctrl[:]=policy.act(d)
        if speed_curve:
            for _ in range(policy.physics_steps):
                v=d.qvel[dofs]
                motor_limit=np.clip(stall*(1-np.abs(v)/no_load),0.,rated)
                model.actuator_forcerange[:,0]=np.where(v<0.,-motor_limit,-rated)
                model.actuator_forcerange[:,1]=np.where(v>0.,motor_limit,rated)
                mj.mj_step(model,d)
        else:
            mj.mj_step(model,d,nstep=policy.physics_steps)
        com=d.subtree_com[policy.torso]
        lateral.append(abs(com[1]-start[1]))
        rot=d.xmat[policy.torso].reshape(3,3)
        tilts.append(float(np.rad2deg(np.arccos(np.clip(initial@rot[:,2],-1.,1.)))))
        yaws.append(float(np.rad2deg(np.arctan2(rot[1,0],rot[0,0]))))
        xyz.append(d.site_xpos[sites].copy());zmin.append([float(d.geom_xpos[g,2]+(verts@d.geom_xmat[g].reshape(3,3)[2]).min()) for g,verts in feet])
        peaks.append(float(np.abs(d.actuator_force).max()))
        normal=np.zeros(2); slip=np.zeros(2); other=0.
        for j,c in enumerate(d.contact):
            if floor not in c.geom:continue
            g=c.geom2 if c.geom1==floor else c.geom1
            six=np.empty(6);mj.mj_contactForce(model,d,j,six)
            F=max(0.,six[0])
            if g not in geom_to_side:
                other+=F;continue
            side=geom_to_side[g]; normal[side]+=F
            # Lateral tangential slip at the material contact point from the spatial twist.
            mj.mj_objectVelocity(model,d,mj.mjtObj.mjOBJ_SITE,sites[side],six,0)
            v=six[3:]+np.cross(six[:3],c.pos-d.site_xpos[sites[side]])
            slip[side]+=F*np.linalg.norm(v[:2])
        slip/=np.maximum(normal,1e-6);slips.extend(slip[normal>3.].tolist())
        loads.append(normal);grounds.append(other)
        if guard is not None:
            checks+=1;collision=guard.contacts(d.qpos[7:]);collisions+=bool(collision)
            if collision and bad is None:bad=collision
        if com[2]<.13 or tilts[-1]>40 or other>2.:break
    n=len(xyz);t=.02*np.arange(1,n+1)
    ev=swing_events(t,np.array(xyz),np.array(zmin),np.array(loads))
    sequence=[e['side'] for e in ev]
    nalt=sum(a!=b for a,b in zip(sequence,sequence[1:]))
    dx,dy,dz=d.subtree_com[policy.torso]-start
    counts=[sequence.count(s) for s in ('left','right')]
    positive=sum(e['foot_swing_dx_mm']>0 for e in ev)
    model.actuator_forcerange[:]=original_limits
    return dict(case=case['label'],friction=case['mu'],torque_scale=torque_scale,speed_curve=speed_curve,initial_vxy_m_s=case['velocity'],lateral_impulse_Ns=round(impulse,5),
           seconds=n*.02,dcom_m=[float(dx),float(dy),float(dz)],feet_lift_counts=counts,alternating_transitions=nalt,
           eligible_transitions=max(0,len(ev)-1),positive_swing_advances=positive,total_swings=len(ev),
           max_lateral_error_m=float(max(lateral)),max_abs_heading_deg=float(np.abs(yaws).max()),max_tilt_from_stand_deg=float(max(tilts)),
           mean_loaded_contact_slip_mm_s=float(np.mean(slips)*1000),peak_other_ground_N=float(max(grounds)),max_torque_Nm=max(peaks),
           cad_pose_samples=checks,cad_positive_samples=collisions,first_cad_pairs=bad,
           passed=bool(n==steps and dx>.035*seconds and min(counts)>=seconds and nalt>=.95*max(0,len(ev)-1)
                       and positive>=.95*len(ev) and max(lateral)<.18 and np.max(np.abs(yaws))<25 and collisions==0))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene',type=Path,default=HERE.parent/'model/scene.xml')
    p.add_argument('--params',type=Path,default=HERE/'parameters.json')
    p.add_argument('--seconds',type=float,default=12.)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--cad',action='store_true',help='check all sampled 50 Hz joint poses against the bundled detailed guard')
    args=p.parse_args()
    m=mj.MjModel.from_xml_path(str(args.scene.resolve()))
    guard=None
    if args.cad:
        from cad_guard import CadGuard
        guard=CadGuard()
    cases=[
        dict(label='nominal',velocity=[0.,0.],mu=None,push=0.),
        dict(label='start_A',velocity=[.012,-.008],mu=None,push=0.),
        dict(label='start_B',velocity=[-.012,.008],mu=None,push=0.),
        dict(label='lower_friction',velocity=[0.,0.],mu=.50,push=0.),
        dict(label='higher_friction',velocity=[0.,0.],mu=.90,push=0.),
        dict(label='left_push',velocity=[0.,0.],mu=None,push=2.),
        dict(label='right_push',velocity=[0.,0.],mu=None,push=-2.)]
    friction=m.geom_friction.copy();pair=m.pair_friction.copy()
    floor=m.geom('ground').id
    contacts=(m.pair_geom1==floor)|(m.pair_geom2==floor)
    result=[]
    for case in cases:
        m.geom_friction[:]=friction;m.pair_friction[:]=pair
        if case['mu'] is not None:
            m.pair_friction[contacts,:2]=case['mu']
            m.geom_friction[(m.geom_contype!=0)|(m.geom_conaffinity!=0),0]=case['mu']
        r=run(m,args.params,args.seconds,case,guard)
        result.append(r)
        print(r['case'],r['passed'],r['seconds'],np.round(r['dcom_m'],3),r['feet_lift_counts'],r['cad_positive_samples'],flush=True)
    out=dict(method='50Hz post-step sample; whole visible sole CAD vertices for flight and overlapping opposite support. MuJoCo rigid contact remains active. Baseline gait policy; nonzero sustained start velocities are a reset perturbation, and each pulse is 0.12 s at the torso COM.',scene_robot_sha256=hashlib.sha256((args.scene.parent/'robot.xml').read_bytes()).hexdigest(),
             policy_parameters_sha256=hashlib.sha256(args.params.read_bytes()).hexdigest(),results=result)
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(out,indent=2)+'\n')

if __name__=='__main__': main()
