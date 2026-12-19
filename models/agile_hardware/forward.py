"""Frozen 50 Hz feedback benchmark on each free-base duck. No training or tuning.

Run with the project's RL Python:
    python -B agile_hardware/forward.py --seconds 20
    python -B agile_hardware/forward.py --models original --crosscheck
"""
from pathlib import Path
from types import SimpleNamespace
import sys, json, argparse
import numpy as np
import mujoco as mj

D=Path(__file__).resolve().parent
RUN=D.parent/'duck_torque/run'
sys.path.insert(0,str(RUN))
from walk import TorqueWalk, TrimPolicy, evaluate, swing_events, sha, save
from verify_walk import sole_vertices
SCENES={'original':RUN/'original.xml', 'full':D/'model/full.xml', 'pod':D/'model/pod.xml'}
PARAMS=RUN/'reference.json'
LIMITS=RUN/'limits.json'
SIDES=('left','right')
ORDER=['left_hip_yaw','left_hip_roll','left_hip_pitch','left_knee','left_ankle',
       'neck_pitch','head_pitch','head_yaw','head_roll','mouth',
       'right_hip_yaw','right_hip_roll','right_hip_pitch','right_knee','right_ankle']

class Feedback:
    """Run the actual TrimPolicy. Only the controller's index space has 15 slots."""
    def __init__(self,m):
        self.policy=p=TrimPolicy(m,PARAMS)
        self.idx=np.array([ORDER.index(m.actuator(i).name) for i in range(m.nu)])
        assert self.idx.tolist() in [list(range(15)),[0,1,2,3,4,5,10,11,12,13,14]]
        self.lower,self.upper,self.preload=p.lower,p.upper,p.preload
        self.live=m
        if m.nu==11:
            for field in ['ctrl_ref','preload','lower','upper']:
                setattr(p,field,self.expand(getattr(p,field)))
            p.model=SimpleNamespace(actuator_ctrlrange=self.expand(m.actuator_ctrlrange))
        self.period=float(np.clip(p.p[0],.32,1.30))

    def expand(self,a):
        v=np.zeros((15,*a.shape[1:]))
        v[self.idx]=a
        return v

    def act(self,d):
        if self.live.nu==15:
            return self.policy.act(d)
        live=SimpleNamespace(ctrl=self.expand(d.ctrl),xmat=d.xmat,subtree_com=d.subtree_com,qvel=d.qvel)
        return self.policy.act(live)[self.idx]

class Trial:
    """Reuse TorqueWalk physics and CAD-sole measurement with a zero residual."""
    _measure=TorqueWalk._measure
    _integrate=TorqueWalk._integrate
    def __init__(self,scene,ratio,lag):
        self.scene=scene
        self.model=m=mj.MjModel.from_xml_path(str(scene))
        self.data=d=mj.MjData(m)
        self.measurement=mj.MjData(m)
        self.torso=m.body('torso').id
        self.ground=m.geom('ground').id
        self.site_ids=[m.site(s+'_sole').id for s in SIDES]
        self.visual=[sole_vertices(m,s) for s in SIDES]
        self.foot={i:j for i in range(m.ngeom) for j,s in enumerate(SIDES)
                   if m.geom(i).name.startswith(s+'_sole_') or m.geom(i).name==s+'_foot_shell'}
        self.spatial=np.empty((2,6));self.buffer=np.empty(6)
        assert m.jnt_type[m.joint('root').id]==mj.mjtJoint.mjJNT_FREE and not m.neq
        assert not np.any(m.body_mocapid>=0) and np.all(m.actuator_forcelimited)
        assert np.allclose(m.actuator_gear[:,0],1) and np.all(m.actuator_biasprm[:,0]==0)
        assert np.allclose(m.actuator_forcerange[:,1],.980665)
        assert np.allclose(m.actuator_forcerange[:,0],-.980665)
        assert .5<=ratio<=1 and 0<=lag<=20
        self.ratio=ratio;self.lag=lag
        m.actuator_forcerange[:]*=ratio
        self.rating=m.actuator_forcerange[:,1].copy()
        self.tags=[m.actuator(i).name for i in range(m.nu)]
        joints=m.actuator_trnid[:,0]
        assert self.tags==[m.joint(int(j)).name for j in joints]
        self.qa=m.jnt_qposadr[joints]
        self.ref=Feedback(m);self.period=self.ref.period
        self.dt=.02;self.substeps=self.ref.policy.physics_steps
        assert self.substeps==20
        self.tau,self.raw,self.q,self.vel=np.empty((4,self.substeps,m.nu))
        self.log=True;self.trace=[]
        limits=json.loads(LIMITS.read_text())
        self.envelope=np.radians([limits[k] for k in self.tags])
        mj.mj_resetDataKeyframe(m,d,m.key('stand').id)
        d.qvel[:2]=0.
        mj.mj_forward(m,d)
        self.ref.policy.reset(d)
        self.origin=d.subtree_com[self.torso].copy()
        self.up=d.xmat[self.torso].reshape(3,3)[:,2].copy()
        self.step_count=0
        self._measure()

    def step(self):
        # Mirrors the original zero-residual path, including the second clip.
        d,m,r=self.data,self.model,self.ref
        target=np.clip(r.act(d)-r.preload,r.lower,r.upper)+r.preload
        target=np.clip(target,*m.actuator_ctrlrange.T)
        previous=d.ctrl.copy()
        d.ctrl[:]+=np.clip(target-d.ctrl,-np.radians(120)*self.dt,np.radians(120)*self.dt)
        self._integrate(previous)
        self.step_count+=1
        self._measure()
        if self.tilt>.60: return 'fall_or_heading','tilt'
        if self.com[2]<.72*self.origin[2]: return 'fall_or_heading','low_com'
        if abs(self.yaw)>.75: return 'fall_or_heading','heading'
        if self.other>2.: return 'nonfoot_contact',None
        lo,hi=self.envelope.T
        idx=np.flatnonzero((self.q[-1]<lo)|(self.q[-1]>hi))
        if len(idx): return 'walk_envelope',self.tags[idx[0]]
        idx=np.flatnonzero(np.any((self.q<lo)|(self.q>hi),axis=0))
        if len(idx): return 'substep_envelope',self.tags[idx[0]]
        return None,None

    def measure(self):
        return (self.data.qpos.copy(),self.data.ctrl.copy(),self.com,self.pos,self.clear,self.force,
                self.slip,self.yaw,self.tilt,self.measurement.xpos[self.torso].copy())

def benchmark(scene,seconds,ratio,lag,output):
    e=Trial(scene,ratio,lag)
    steps=round(seconds/e.dt)
    assert steps>=2
    log=[e.measure()]
    for _ in range(steps):
        reason,detail=e.step()
        log.append(e.measure())
        if reason:break
    assert not e.data.warning.number.any()
    states,cmd,com,sole,clear,load,slip,yaw,tilt,torso=map(np.asarray,zip(*log))
    t=np.arange(len(log))*e.dt
    events=swing_events(t,sole,clear,load)
    fwd=[v for v in events if v['foot_swing_dx_mm']>1]
    sides=[v['side'] for v in fwd]
    lifts=[v['fully_clear_mm'] for v in fwd]
    tau,raw,q,vel=map(np.concatenate,zip(*e.trace))
    np.testing.assert_allclose(np.clip(raw,-e.rating,e.rating),tau,atol=1e-10)
    hit=np.abs(tau)>=e.rating-1e-6
    axes={}
    for i,name in enumerate(e.tags):
        edges=np.diff(np.r_[False,hit[:,i],False].astype(int))
        duration=np.where(edges==-1)[0]-np.where(edges==1)[0]
        axes[name]=dict(hit_pct=float(100*hit[:,i].mean()),rms_Nm=float(np.sqrt(np.mean(tau[:,i]**2))),
               peak_Nm=float(np.abs(tau[:,i]).max()),max_ms=int(max(duration,default=0)),
               pd_p99_Nm=float(np.quantile(abs(raw[:,i]),.99)),pd_peak_Nm=float(abs(raw[:,i]).max()),
               max_speed_rad_s=float(np.max(abs(vel[:,i]))),q_deg=np.degrees([q[:,i].min(),q[:,i].max()]).tolist())
    legs=[i for i,k in enumerate(e.tags) if k.startswith(('left_','right_'))]
    worst=max((e.tags[i] for i in legs),key=lambda k:axes[k]['rms_Nm'])
    r=dict(mujoco=mj.__version__,scene_sha256=sha(scene),reference_sha256=sha(PARAMS),limits_sha256=sha(LIMITS),
           axes_count=e.model.nu,mass_kg=float(e.model.body_mass.sum()),runtime_target_s=steps*e.dt,
           seconds=float(t[-1]),reason=reason or 'time_limit',detail=detail,
           fell=detail in ('low_com','tilt'),completed_horizon=reason is None,ratio=ratio,lag_ms=lag,
           force_cap_Nm=float(e.rating[0]),mu=float(e.model.geom_friction[e.ground,0]),
           dx_m=float(com[-1,0]-com[0,0]),dy_m=float(com[-1,1]-com[0,1]),
           max_lateral_m=float(np.max(np.abs(com[:,1]-com[0,1]))),
           torso_displacement_m=(torso[-1]-torso[0]).tolist(),peak_tilt_deg=float(np.degrees(max(tilt))),
           peak_yaw_deg=float(np.degrees(max(abs(yaw)))),forward=[sides.count(s) for s in SIDES],
           alternations=sum(i!=j for i,j in zip(sides,sides[1:])),
           median_lift_mm=float(np.median(lifts)) if lifts else None,min_forward_lift_mm=min(lifts,default=None),
           min_sole_z_mm=(clear.min(axis=0)*1000).tolist(),max_sole_z_mm=(clear.max(axis=0)*1000).tolist(),
           loaded_slip_mm_s=float(slip[load>3].mean()*1000) if np.any(load>3) else None,
           sum_square_Nm2=float(np.sum(np.mean(tau**2,axis=0))),
           leg_sum_square_Nm2=float(np.sum(np.mean(tau[:,legs]**2,axis=0))),
           worst_leg_rms_name=worst,worst_leg_rms_Nm=axes[worst]['rms_Nm'],
           leg_peak_Nm=float(np.max(abs(tau[:,legs]))),leg_pd_peak_Nm=float(np.max(abs(raw[:,legs]))),
           axis_ms_pct=float(100*hit.mean()),any_axis_hit_pct=float(100*hit.any(1).mean()),
           any_leg_hit_pct=float(100*hit[:,legs].any(1).mean()),
           out_of_bounds_ms=int(np.any((q<e.envelope[:,0])|(q>e.envelope[:,1]),axis=1).sum()),
           axes=axes,events=events)
    save(output.with_suffix('.json'),r)
    np.savez_compressed(output.with_suffix('.npz'),t=t,qpos=states,ctrl=cmd[1:],com=com,sole=sole,clear=clear,
                        loads=load,slip=slip,yaw=yaw,tilt=tilt,torso=torso,dt=e.dt,torque=tau,requested=raw,
                        angles=q,vel=vel,actuators=e.tags,lag_ms=lag,ratio=ratio)
    return r

def crosscheck(r,scene):
    stock=evaluate(scene=scene,parameters=PARAMS,seconds=r['runtime_target_s'],ratio=r['ratio'],lag=r['lag_ms'])
    def compare(ref,new):
        for k,v in ref.items():
            if k=='dv':continue
            if isinstance(v,dict): compare(v,new[k])
            elif isinstance(v,(float,list)):np.testing.assert_allclose(v,new[k] or 0,atol=1e-11,rtol=1e-11)
            else: assert v==new[k],(k,v,new[k])
    compare(stock,r)
    return True


def check_pod_projection(r,scene):
    """Apply a separate 15-slot controller to a shadow of the same 11-axis states."""
    e=Trial(scene,r['ratio'],r['lag_ms'])
    m=mj.MjModel.from_xml_path(str(SCENES["original"]))
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key("stand").id)
    mj.mj_forward(m,d)
    active=[i for i,k in enumerate(ORDER) if k in e.tags]
    joints=e.model.actuator_trnid[:,0]
    qadr=e.model.jnt_qposadr[joints]
    m.key_ctrl[m.key("stand").id,active]=e.model.key_ctrl[e.model.key("stand").id]
    m.key_qpos[m.key("stand").id,m.jnt_qposadr[m.actuator_trnid[active,0]]]=e.model.key_qpos[e.model.key("stand").id,qadr]
    m.jnt_range[m.actuator_trnid[active,0]]=e.model.jnt_range[joints]
    m.actuator_ctrlrange[active]=e.model.actuator_ctrlrange
    ref=TrimPolicy(m,PARAMS)
    frames=round(r["seconds"]/e.dt)
    err=0.
    for step in range(frames):
        d.subtree_com[ref.torso]=e.data.subtree_com[e.torso]
        d.xmat[ref.torso]=e.data.xmat[e.torso]
        d.qvel[:6]=e.data.qvel[:6]
        d.ctrl[active]=e.data.ctrl
        if step==0:ref.reset(d)
        target=np.clip(ref.act(d)-ref.preload,ref.lower,ref.upper)+ref.preload
        target=np.clip(target,*m.actuator_ctrlrange.T)
        pred=d.ctrl+np.clip(target-d.ctrl,-np.radians(120)*e.dt,np.radians(120)*e.dt)
        reason,detail=e.step()
        err=max(err,float(np.max(abs(e.data.ctrl-pred[active]))))
    assert (reason or "time_limit")==r["reason"] and detail==r["detail"]
    assert err<1e-11
    return dict(frames=frames,max_abs_ctrl_diff_rad=err,controller_slots=active)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--seconds',type=float,default=20.)
    p.add_argument('--ratio',type=float,default=1.)
    p.add_argument('--lag',type=int,default=0)
    p.add_argument('--models',nargs='+',choices=SCENES,default=list(SCENES))
    p.add_argument('--out',type=Path,default=D/'forward')
    p.add_argument('--crosscheck',action='store_true')
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    for k in args.models:
        r=benchmark(SCENES[k],args.seconds,args.ratio,args.lag,args.out/k)
        if args.crosscheck:
            if r['axes_count']==15:
                r['matches_original_TorqueWalk_evaluator']=crosscheck(r,SCENES[k])
            else:
                r['vs_standalone_15_channel_reference']=check_pod_projection(r,SCENES[k])
            save(args.out/(k+'.json'),r)
        print(k,{j:v for j,v in r.items() if j not in ['axes','events']},flush=True)
