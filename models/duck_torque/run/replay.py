"""Replay position commands on a free robot and measure footfalls, motion and clearances."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
SIDES = ("left", "right")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sole_vertices(model, side):
    geom = model.geom("vis_" + side + "_foot").id
    mesh = model.geom_dataid[geom]
    addr, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    return geom, np.asarray(model.mesh_vert[addr:addr + count], dtype=float)


def swing_events(t, xyz, zmin, loads):
    """Include a flight only when unloaded continuously, clearing the whole CAD sole."""
    flights = []
    for side in range(2):
        unloaded = loads[:,side] < 1.
        changes = np.diff(np.r_[False, unloaded, False].astype(int))
        for start, end in zip(np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)):
            if start == 0 or end >= len(t):
                continue
            duration = t[end] - t[start]
            h = zmin[start:end,side].max()
            opposite_loaded = np.mean(loads[start:end,1-side] > 3.)
            forward = xyz[end,side,0] - xyz[start,side,0]
            if duration < .025 or h < .0015 or opposite_loaded < .85:
                continue
            flights.append(dict(side=SIDES[side], lift_s=round(float(t[start]),4),
                land_s=round(float(t[end]),4), duration_s=round(float(duration),4),
                fully_clear_mm=round(float(h*1000),3),
                foot_swing_dx_mm=round(float(forward*1000),3),
                landing_x_m=round(float(xyz[end,side,0]),5),
                leading_relative_other_at_landing_mm=round(float((xyz[end,side,0]-xyz[end,1-side,0])*1000),2),
                other_foot_support_fraction=round(float(opposite_loaded),4)))
    flights.sort(key=lambda row: row["land_s"])
    return flights


def replay(scene, command_path, output, cad_every=0, cadence=None, guard_root=None):
    with np.load(command_path,allow_pickle=False) as data:
        commands=data["ctrl"]
        sidecar=command_path.with_suffix('.json')
        meta=json.loads(sidecar.read_text()) if sidecar.exists() else {}
        lag=int(data.get('lag_ms',meta.get('lag_ms',0)))
        ratio=float(data.get('ratio',meta.get('ratio',1.)))
        mu=float(data.get('mu',meta.get('mu',.75)))
        control_dt=float(data["dt"]) if cadence is None else cadence
        initial_velocity=np.asarray(data.get("initial_horizontal_velocity_m_s", [0., 0.]),dtype=float)
    if initial_velocity.shape!=(2,) or not np.isfinite(initial_velocity).all():
        raise ValueError("Invalid initial horizontal velocity")
    model=mj.MjModel.from_xml_path(str(scene.resolve()))
    model.actuator_forcerange[:]*=ratio
    for gi in range(model.ngeom):
        name=model.geom(gi).name or ""
        if name=="ground" or name.startswith(("left_sole_","right_sole_")) or name in ("left_foot_shell","right_foot_shell"):
            model.geom_friction[gi,0]=mu
    dt=float(model.opt.timestep)
    assert np.isclose(dt,.001)
    hold=round(control_dt/dt)
    if hold<1 or not np.isclose(control_dt,hold*dt) or commands.ndim!=2 or len(commands)==0 or commands.shape[1]!=model.nu or not np.isfinite(commands).all():
        raise ValueError("Invalid control array or control period")
    if cad_every<0:
        raise ValueError("CAD interval must be nonnegative")
    dynamics=mj.MjData(model)
    mj.mj_resetDataKeyframe(model,dynamics,model.key("stand").id)
    dynamics.qvel[:2]=initial_velocity
    mj.mj_forward(model,dynamics)
    # Observe after integration without changing solver warm-start or the
    # dynamical/controller state during independent command replay.
    data=mj.MjData(model)
    mj.mj_copyData(data,model,dynamics)
    if any(model.body_mocapid>=0) or model.neq or model.nu!=15 or model.jnt_type[model.joint("root").id]!=mj.mjtJoint.mjJNT_FREE:
        raise ValueError("Expected a free robot with 15 actuators and no equality constraints or mocap bodies")
    torso=model.body("torso").id
    sites=[model.site(side+"_sole").id for side in SIDES]
    feet=[sole_vertices(model,side) for side in SIDES]
    geometries={i:s for s,side in enumerate(SIDES) for i in range(model.ngeom)
                if model.geom(i).name.startswith(side+"_sole_") or model.geom(i).name==side+"_foot_shell"}
    floor=model.geom("ground").id
    joint_ids=model.actuator_trnid[:,0]; qadr=model.jnt_qposadr[joint_ids]
    qnames=[model.joint(int(j)).name for j in joint_ids]
    guard=None
    if cad_every:
        sys.path.insert(0,str((guard_root or scene.parent.parent).resolve()))
        sys.path.insert(0,str(HERE.parent))
        from stance.guard import CadGuard
        guard=CadGuard()
        guard_idx=[qnames.index(j) for j in guard.joint_names]
    qref=np.array(data.qpos);baseZ=data.subtree_com[torso,2]
    upref=data.xmat[torso].reshape(3,3)[:,2].copy()
    n=len(commands)*hold+1
    t=np.arange(n)*dt
    hist={k:np.empty((n,*dims)) for k,dims in
          dict(qpos=(model.nq,),qvel=(model.nv,),com=(3,),sole=(2,3),clear=(2,),loads=(2,),
               other_N=(),tilt_deg=(),heading_deg=(),slip=(2,),torque_Nm=(15,)).items()}
    buf=np.empty(6);spatial=np.empty((2,6));contact_counts=Counter();collision_samples=0
    first_hit={};cad_samples=0
    applied=np.empty((n-1,model.nu))
    for i in range(n):
        if i:
            ci=(i-1-lag)//hold
            dynamics.ctrl[:]=commands[ci] if ci>=0 else model.key_ctrl[model.key("stand").id]
            mj.mj_step(model,dynamics)
            applied[i-1]=dynamics.actuator_force
            mj.mj_copyState(model,dynamics,data,mj.mjtState.mjSTATE_INTEGRATION)
            mj.mj_forward(model,data)
        hist['qpos'][i]=data.qpos;hist['qvel'][i]=data.qvel
        hist['com'][i]=data.subtree_com[torso]
        sole=data.site_xpos[sites]
        hist['sole'][i]=sole
        for s,(g,vertices) in enumerate(feet):
            hist['clear'][i,s]=data.geom_xpos[g,2]+np.min(vertices@data.geom_xmat[g].reshape(3,3)[2])
            mj.mj_objectVelocity(model,data,mj.mjtObj.mjOBJ_SITE,sites[s],spatial[s],0)
        rot=data.xmat[torso].reshape(3,3)
        hist['tilt_deg'][i]=np.rad2deg(np.arccos(np.clip(upref@rot[:,2],-1,1)))
        hist['heading_deg'][i]=np.rad2deg(np.arctan2(rot[1,0],rot[0,0]))
        hist['torque_Nm'][i]=data.actuator_force
        forces=np.zeros(2);sliding=np.zeros(2);other=0.
        for j,contact in enumerate(data.contact):
            a,b=contact.geom
            if a!=floor and b!=floor: continue
            foot_geom=b if a==floor else a
            mj.mj_contactForce(model,data,j,buf);f=max(0.,buf[0])
            if foot_geom not in geometries:
                other+=f
                continue
            s=geometries[foot_geom]
            forces[s]+=f
            # Velocity of this material point on the foot, expressed in the floor frame.
            w=spatial[s,:3];r=contact.pos-sole[s]
            vx=spatial[s,3]+w[1]*r[2]-w[2]*r[1];vy=spatial[s,4]+w[2]*r[0]-w[0]*r[2]
            sliding[s]+=f*np.hypot(vx,vy)
        hist['loads'][i]=forces;hist['other_N'][i]=other;hist['slip'][i]=sliding/np.maximum(forces,1e-8)
        if guard and (i%cad_every==0 or i==n-1):
            cad_samples+=1
            pairs=guard.contacts(data.qpos[qadr][guard_idx])
            if pairs:
                collision_samples+=1
                for a,b in pairs:
                    pair=" / ".join((a,b));contact_counts[pair]+=1
                    if pair not in first_hit:first_hit[pair]=round(float(t[i]),4)
    events=swing_events(t,hist['sole'],hist['clear'],hist['loads'])
    steps=[e for e in events if e["foot_swing_dx_mm"]>1.]
    com_delta=hist['com'][-1]-hist['com'][0]
    slip=hist['slip'][hist['loads']>3.]
    force_max=float(np.max(np.abs(hist['torque_Nm'])))
    low,high=model.actuator_forcerange.T
    expected_ctrl=model.key_ctrl[model.key("stand").id]
    control_slew=float(np.rad2deg(np.max(np.abs(np.diff(np.vstack([expected_ctrl,commands]),axis=0))))/control_dt)
    foot_positions=hist['sole'][-1,:,:2]-hist['sole'][0,:,:2]
    alt=sum(a['side']!=b['side'] for a,b in zip(events,events[1:]))
    fall=np.where((hist['tilt_deg']>45)|(hist['com'][:,2]<baseZ*.7)|(hist['other_N']>1))[0]
    report=dict(lag_ms=lag,mu=mu,ratio=ratio,model_sha256=digest(scene),command_sha256=digest(command_path),duration_s=round(float(t[-1]),4),
          dt_s=dt,ctrl_dt_s=control_dt,free_base=True,external_forces=False,initial_pose="stand",
          initial_horizontal_velocity_m_s=initial_velocity.tolist(),
          mass_kg=float(np.sum(model.body_mass)),com_delta_xyz_m=com_delta.tolist(),
          foot_total_xy_m=foot_positions.tolist(),mean_forward_m_s=float(com_delta[0]/t[-1]),
          max_tilt_from_reference_deg=float(hist['tilt_deg'].max()),end_heading_deg=float(hist['heading_deg'][-1]),
          max_abs_heading_deg=float(np.abs(hist['heading_deg']).max()),min_com_height_m=float(hist['com'][:,2].min()),
          first_fall_s=None if len(fall)==0 else float(t[fall[0]]),
          peak_other_body_ground_N=float(hist['other_N'].max()),
          max_abs_torque_Nm=force_max,torque_limits_observed=bool(np.all(hist['torque_Nm']<=high+1e-7) and np.all(hist['torque_Nm']>=low-1e-7)),
          max_ctrl_slew_deg_s=control_slew,
          mean_loaded_contact_point_slip_mm_s=0. if not len(slip) else float(slip.mean()*1000),
          foot_CAD_min_z_mm=(hist['clear'].min(axis=0)*1000).tolist(),
          events=events,counts=dict(Counter(e['side'] for e in events)),alternating_transitions=alt,
          forward_counts={s:sum(e['side']==s for e in steps) for s in SIDES},
          alternating_forward_transitions=sum(a['side']!=b['side'] for a,b in zip(steps,steps[1:])),
          peak_vertical_force_per_foot_N=hist['loads'].max(axis=0).tolist(),
          peak_total_vertical_force_N=float(np.max(hist['loads'].sum(axis=1))),
          max_joint_limit_overshoot_deg=dict(zip(qnames,np.rad2deg(np.maximum(0.,
              np.maximum(model.jnt_range[joint_ids,0]-hist['qpos'][:,qadr].min(axis=0),
                         hist['qpos'][:,qadr].max(axis=0)-model.jnt_range[joint_ids,1]))).tolist())),
          CAD=dict(cad_every_physics_steps=cad_every,samples=cad_samples,with_overlap=collision_samples,pair_counts=dict(contact_counts),first_s=first_hit))
    with np.load(command_path,allow_pickle=False) as reference:
        if 'torque' in reference:
            report['max_absolute_tau_error']=float(abs(reference['torque']-applied).max())
            report['max_angle_error_rad']=float(abs(reference['angles']-hist['qpos'][1:,qadr]).max())
            np.testing.assert_allclose(reference['torque'],applied,atol=1.e-8)
            np.testing.assert_allclose(reference['angles'],hist['qpos'][1:,qadr],atol=1.e-8)
    report['median_clearance_mm']=float(np.median([s['fully_clear_mm'] for s in steps])) if steps else None
    report['peak_demand_above_23N_pct']={}
    for i,s in enumerate(SIDES):
        k=3+10*i
        sat=abs(applied[:,k])>=high[k]-1.e-6
        if sat.any():report['peak_demand_above_23N_pct'][s]=100*float(np.mean(hist['loads'][:-1,i][sat]>23.))
    output.parent.mkdir(parents=True,exist_ok=True)
    output.with_suffix(".json").write_text(json.dumps(report,ensure_ascii=False,indent=2)+"\n")
    np.savez_compressed(output.with_suffix(".npz"),t=t,**hist)
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene",type=Path,default=HERE/"scene.xml")
    p.add_argument("--commands",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    p.add_argument("--cad-every",type=int,default=0)
    p.add_argument("--guard-root",type=Path)
    args=p.parse_args()
    record=replay(args.scene,args.commands,args.output,args.cad_every,guard_root=args.guard_root)
    print({k:record[k] for k in ("duration_s","com_delta_xyz_m","counts","alternating_transitions","first_fall_s","CAD")})
