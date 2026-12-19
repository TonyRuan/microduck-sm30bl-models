"""Record shaft torque/speed and rerun the same free walking policy with an output torque-speed limit."""
from pathlib import Path
import argparse
import hashlib
import json
import sys

import mujoco as mj
import numpy as np

HERE=Path(__file__).resolve().parent
WALK=HERE.parent
sys.path.insert(0,str(WALK/'learning'))
sys.path.insert(0,str(WALK))
from policy import WavePolicy
from verify_walk import sole_vertices,swing_events

RATED=10*0.0980665
STALL=30*0.0980665
SPEED=np.deg2rad(60.)/.137


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def longest(trace):
    limits=np.diff(np.r_[False,trace,False].astype(int))
    lengths=np.flatnonzero(limits==-1)-np.flatnonzero(limits==1)
    return int(lengths.max(initial=0))


def audit(scene,params,seconds,limited,speed_factor,torque_factor,braking_curve=False):
    m=mj.MjModel.from_xml_path(str(scene))
    dt=float(m.opt.timestep)
    policy=WavePolicy(m,params)
    ids=m.actuator_trnid[:,0]
    names=[m.joint(int(j)).name for j in ids]
    assert len(names)==len(set(names))==15 and np.allclose(m.actuator_gear[:,0],1.)
    assert np.all(m.actuator_forcelimited) and np.allclose(m.actuator_forcerange,[-RATED,RATED])
    dof=m.jnt_dofadr[ids]
    v0=SPEED*speed_factor
    rated=RATED*torque_factor
    stall=STALL*torque_factor
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id)
    mj.mj_forward(m,d)
    policy.reset(d)
    sites=[m.site(side+'_sole').id for side in ('left','right')]
    feet=[sole_vertices(m,side) for side in ('left','right')]
    face={i:j for j,s in enumerate(('left','right')) for i in range(m.ngeom) if
          m.geom(i).name.startswith(s+'_sole_') or m.geom(i).name==s+'_foot_shell'}
    floor=m.geom('ground').id
    force=np.zeros(6)
    tau=[];vel=[];limiting=[];t=[];xyz=[];zmin=[];loads=[];tilts=[];other_loads=[]
    com0=d.subtree_com[policy.torso].copy()
    zref=d.xmat[policy.torso].reshape(3,3)[:,2].copy()
    firstfall=None
    steps=round(seconds/dt);action_interval=round(policy.dt/dt)
    max_env_err=0.
    m.actuator_forcerange[:]=[-rated,rated]
    for k in range(steps):
        if k%action_interval==0:
            d.ctrl[:]=policy.act(d)
        v=d.qvel[dof].copy()
        # At positive speed a positive torque is motoring, negative torque braking.
        # At standstill the stalled torque rating is higher than the continuous cap.
        mot=np.clip(stall*(1.-np.abs(v)/v0),0.,rated)
        if limited:
            m.actuator_forcerange[:,0]=np.where((v<0.)|braking_curve,-mot,-rated)
            m.actuator_forcerange[:,1]=np.where((v>0.)|braking_curve,mot,rated)
        mj.mj_step(m,d)
        f=d.actuator_force.copy()
        assert np.allclose(v,d.actuator_velocity,atol=2e-8)
        raw=m.actuator_gainprm[:,0]*d.ctrl+m.actuator_biasprm[:,0]+m.actuator_biasprm[:,1]*d.actuator_length+m.actuator_biasprm[:,2]*d.actuator_velocity
        rated_only=np.clip(raw,-rated,rated)
        clamped=np.clip(rated_only,m.actuator_forcerange[:,0],m.actuator_forcerange[:,1])
        assert np.allclose(clamped,f,atol=1.e-8)
        limiting.append(np.abs(f-rated_only)>1.e-6)
        if limited:
            allowed=np.where((f*v>0.)|braking_curve,mot,rated)
            max_env_err=max(max_env_err,float((np.abs(f)-allowed).max()))
        t.append(k*dt);tau.append(f);vel.append(v)
        xyz.append(d.site_xpos[sites].copy())
        zmin.append([float(d.geom_xpos[g,2]+(verts@d.geom_xmat[g].reshape(3,3)[2]).min()) for g,verts in feet])
        cur=np.zeros(2);other=0.
        for ci,c in enumerate(d.contact):
            if floor not in (c.geom1,c.geom2):continue
            g=c.geom2 if c.geom1==floor else c.geom1
            mj.mj_contactForce(m,d,ci,force)
            normal=max(0.,float(force[0]))
            if g in face:cur[face[g]]+=normal
            else:other+=normal
        loads.append(cur);other_loads.append(other)
        tilt=np.rad2deg(np.arccos(np.clip(d.xmat[policy.torso].reshape(3,3)[:,2]@zref,-1.,1.)))
        tilts.append(tilt)
        if tilt>45. or d.subtree_com[policy.torso,2]<com0[2]*.7 or other>1.:
            firstfall=k*dt
            break
    assert max_env_err<2.e-8
    tt=np.array(t);omega=np.array(vel);nm=np.array(tau)
    power=omega*nm
    distance=d.subtree_com[policy.torso]-com0
    limits_pred=np.where(power>0.,np.clip(stall*(1.-np.abs(omega)/v0),0.,rated),rated)
    sat=np.abs(nm)>=rated*(1.-1.e-6)
    tight=(power>0.)&(np.abs(nm)>limits_pred+1.e-6)
    clipped=np.array(limiting)
    rows={}
    for i,n in enumerate(names):
        ai=np.abs(omega[:,i]);wi=nm[:,i];pi=power[:,i]
        rows[n]=dict(peak_abs_shaft_rad_s=float(ai.max()),peak_abs_shaft_deg_s=float(np.rad2deg(ai.max())),
                     max_no_load_speed_fraction=float(ai.max()/v0),max_motoring_speed_rad_s=float(ai[pi>0.].max(initial=0.)),
                     shaft_torque_at_peak_speed_nm=float(wi[ai.argmax()]),peak_speed_power_w=float(pi[ai.argmax()]),
                     motoring_line_margin_Nm=float((stall*(1.-ai[pi>0.]/v0)-np.abs(wi[pi>0.])).min(initial=stall)),
                     peak_abs_torque_nm=float(np.abs(wi).max()),rms_torque_nm=float(np.sqrt(np.mean(wi**2))),
                     rated_fraction=float(sat[:,i].mean()),longest_continuous_at_rated_s=dt*longest(sat[:,i]),
                     p90_torque_fraction=float(np.mean(np.abs(wi)>=.9*rated)),positive_work_j=float(np.maximum(0.,pi).sum()*dt),
                     negative_work_abs_j=float(np.maximum(0.,-pi).sum()*dt),peak_abs_mech_w=float(np.abs(pi).max()),
                     above_inferred_motoring_envelope_samples=int(tight[:,i].sum()),speed_limited_samples=int(clipped[:,i].sum()))
    ev=swing_events(tt,np.array(xyz),np.array(zmin),np.array(loads))
    seq=[e['side'] for e in ev]
    return dict(torque_speed_limited=limited,cap_braking_by_speed=braking_curve,speed_scale=speed_factor,torque_scale=torque_factor,total_mass_kg=float(m.body_mass.sum()),
                mjsim_steps=len(t),dt_s=dt,first_fall_s=firstfall,elapsed_s=len(t)*dt,
                dcom_m=distance.tolist(),left_right_footfalls=[seq.count(s) for s in ('left','right')],
                alternating_transitions=sum(a!=b for a,b in zip(seq,seq[1:])),max_ref_tilt_deg=float(np.max(tilts)),
                max_other_ground_normal_N=float(np.max(other_loads)),positive_steps=sum(e['foot_swing_dx_mm']>0 for e in ev),
                intervals_motor_at_rated=int(sat.sum()),intervals_outside_inferred_curve=int(tight.sum()),
                intervals_at_speed_restricted_limit=int(clipped.sum()),
                energy_positive_shaft_work_J=float(np.maximum(power,0).sum()*dt),
                energy_negative_shaft_work_abs_J=float(np.maximum(-power,0).sum()*dt),
                worst_any_motor_duration_s=max(v['longest_continuous_at_rated_s'] for v in rows.values()),
                per_joint=rows)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene',type=Path,default=WALK/'model/scene.xml')
    p.add_argument('--params',type=Path,default=WALK/'learning/parameters.json')
    p.add_argument('--seconds',type=float,default=8.)
    p.add_argument('--output',type=Path,default=HERE/'motor_audit.json')
    args=p.parse_args()
    result=dict(shaft='1:1 servo-output / joint, 15 independent signed axes',
                rated_Nm=RATED,stall_Nm=STALL,nominal_unloaded_rad_s=SPEED,
                conservative_stall_line_intersection_rad_s=SPEED*(1-RATED/STALL),
                scene_sha256=sha(args.scene),robot_sha256=sha(args.scene.parent/'robot.xml'),
                policy_sha256=sha(args.params),mujoco=mj.__version__,results={})
    trials=[('nominal_rated_only',False,1.,1.),('nominal_torque_speed',True,1.,1.),
            ('slow_torque_speed',True,.9,1.),('torque_95pct',True,1.,.95),
            ('torque_90pct',True,1.,.90),('torque_90pct_plus_slow',True,.9,.90),
            ('symmetric_braking_sensitivity',True,1.,1.)]
    for label,lim,sp,tq in trials:
        r=audit(args.scene,args.params,args.seconds,lim,sp,tq,braking_curve=(label=='symmetric_braking_sensitivity'))
        result['results'][label]=r
        print(label,r['elapsed_s'],r['dcom_m'],r['left_right_footfalls'],
              r['intervals_outside_inferred_curve'],r['intervals_at_speed_restricted_limit'],r['first_fall_s'],flush=True)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    main()
