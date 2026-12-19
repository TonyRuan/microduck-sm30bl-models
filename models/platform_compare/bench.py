"""Paired tests of free-base robots. SI units. No external stabilizer, reset, pose drive or state feedback from the reference path."""
from __future__ import annotations
import os,sys,json,hashlib,importlib,csv,argparse
from pathlib import Path
from dataclasses import dataclass,asdict
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
CAP=.980665
DT=.001
N=20
INTERVAL=N*DT
SLEW=np.radians(120)*INTERVAL
G=9.80665

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(path,r):path.write_text(json.dumps(r,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def angle(R):return np.arctan2(R[1,0],R[0,0])

@dataclass(frozen=True)
class Trial:
    seconds:float=20.
    speed:float=.08
    turn:float=0.
    stop:bool=False
    push:float=0.     # velocity-equivalent signed lateral impulse, m/s
    at:float=6.
    lag:int=0
    strength:float=1.
    friction:float=.75
    noise_deg:float=0.
    noise_seed:int=0
    step_mm:float=0.
    extra_g:float=0.
    initial_x:float=0.
    initial_y:float=0.
    def command(self,t):
        if self.stop and 5.<=t<8.:return 0.,0.
        return self.speed,self.turn if 4.<=t<9. else 0.

TESTS={'stand':Trial(seconds=6.,speed=0.),'walk':Trial(),'slow':Trial(speed=.05),
       'fast':Trial(speed=.12),'turn':Trial(turn=.15),'turn_r':Trial(turn=-.15),
       'stop':Trial(stop=True),'push':Trial(push=.08),'push_r':Trial(push=-.08),
       'lag10':Trial(lag=10),'lag20':Trial(lag=20),'weak90':Trial(strength=.9),
       'weak80':Trial(strength=.8),'floor':Trial(friction=.5),
       'combined':Trial(strength=.9,friction=.5,lag=10)}
for side in [-1,1]:
    for idx in range(4):
        for impulse in (4,8,12):
            if impulse==8 and idx==0:continue
            TESTS[f'push_{"l" if side==1 else "r"}{impulse}_{idx}']=Trial(push=side*impulse*.01,at=6+idx*.08)
for mm in (3,6,10):
    TESTS[f'step{mm}']=Trial(step_mm=mm)
for extra in (100,250,500):
    TESTS[f'payload{extra}']=Trial(extra_g=extra)
for pct in (70,60,50,40):
    TESTS[f'weak{pct}']=Trial(strength=pct/100)
for radius in (.5,1.,2.):
    for idx in range(6):
        TESTS[f'explore_{radius:g}_{idx}']=Trial(noise_deg=radius,noise_seed=1860+idx)
rng=np.random.default_rng(420)
for idx in range(10):
    TESTS[f'start{idx}']=Trial(initial_x=rng.uniform(-.025,.025),initial_y=rng.uniform(-.025,.025))

class World:
    def __init__(self,kind,step_mm=0.,extra_g=0.,edge=.5):
        self.kind=kind
        self.dir=ROOT/kind
        self.step_mm,self.extra_g=step_mm,extra_g
        if step_mm:
            import xml.etree.ElementTree as ET
            root=ET.parse(self.dir/'scene.xml').getroot()
            root.find('compiler').set('meshdir',str(self.dir/'assets'))
            attributes=root.find('.//geom[@name="ground"]').attrib.copy()
            attributes.update(name='stair',type='box',pos=f"{edge+1.5} 0 {step_mm*.0005}",size=f"1.5 2.0 {step_mm*.0005}")
            ET.SubElement(root.find('worldbody'),'geom',attributes)
            self.model=m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
        else:
            self.model=m=mj.MjModel.from_xml_path(str(self.dir/'scene.xml'))
        if extra_g:
            # Compact test mass, at current torso COM, no parallel-axis shift.
            b=m.body('torso').id
            m.body_mass[b]+=extra_g*.001
            m.body_inertia[b]+=.4*extra_g*.001*.03**2
            mj.mj_setConst(m,mj.MjData(m))
        self.data=mj.MjData(m)
        self.key=m.key('stand').id
        self.ground=m.geom('ground').id
        self.surfaces={self.ground}
        if step_mm:self.surfaces.add(m.geom('stair').id)
        self.body=m.body('torso').id
        self.feet=['left','right'] if kind=='biped' else ['FL','FR','RL','RR']
        self.sites=np.array([m.site(k+'_sole').id for k in self.feet])
        self.map={}
        for gi in range(m.ngeom):
            name=m.geom(gi).name or ''
            for i,f in enumerate(self.feet):
                if name.startswith(f+'_sole_') or name==f+'_foot_shell':self.map[gi]=i
        assert set(self.map.values())==set(range(len(self.feet)))
        self.j=m.actuator_trnid[:,0]
        self.order=[m.joint(int(x)).name for x in self.j]
        self.qa=m.jnt_qposadr[self.j];self.va=m.jnt_dofadr[self.j]
        assert np.array_equal(self.va,np.arange(6,m.nv))
        self.mass=m.body_mass.sum()
        limits=json.loads((self.dir/'walk_limits_deg.json').read_text())
        self.limits=np.radians([limits[k] for k in self.order])
        self.lo,self.hi=m.actuator_ctrlrange.T.copy()
        self.q0=m.key_qpos[self.key,self.qa].copy()
        self.u0=m.key_ctrl[self.key].copy()
        assert m.nq==m.nu+7 and m.jnt_type[0]==mj.mjtJoint.mjJNT_FREE
        assert np.isclose(m.opt.timestep,DT) and np.isclose(m.opt.gravity[2],-G)
        assert np.allclose(m.actuator_forcerange,[-CAP,CAP]) and np.all(m.actuator_forcelimited)
        assert np.allclose(m.actuator_gainprm[:,0],12) and np.allclose(m.actuator_biasprm[:,2],-.22)
        assert np.allclose(m.actuator_gear[:,0],1) and np.allclose(m.dof_damping[self.va],.026)
        assert np.allclose(m.dof_armature[self.va],.00032) and np.allclose(m.dof_frictionloss[self.va],.004)
        self.ctrl_type=None
        self.buf=np.empty(6)
        self.reset(Trial(speed=0.))
    def reset(self,trial):
        m,d=self.model,self.data
        self.trial=trial
        self.rng=np.random.default_rng(trial.noise_seed)
        self.noise=np.zeros(m.nu)
        self.cap=CAP*trial.strength
        m.actuator_forcerange[:]=[-self.cap,self.cap]
        m.geom_friction[[*self.surfaces,*self.map],0]=trial.friction
        mj.mj_resetDataKeyframe(m,d,self.key)
        d.qvel[:2]=[trial.initial_x,trial.initial_y]
        mj.mj_forward(m,d)
        self.initial_com=d.subtree_com[self.body].copy()
        self.initial_R=d.xmat[self.body].reshape(3,3).copy()
        self.initial_feet=d.site_xpos[self.sites].copy()
        self.last=self.u0.copy()
        self.step_i=0
        self.pilot=None
        if trial.speed>0:
            if self.ctrl_type is None:self.ctrl_type=importlib.import_module(self.kind+'.pilot').Pilot
            # Both controllers see a nominal machine, even in unannounced mass tests.
            source=mj.MjModel.from_xml_path(str(self.dir/'scene.xml')) if self.extra_g else m
            self.pilot=self.ctrl_type(source)
    def loads(self):
        d=self.data
        force=np.zeros(len(self.feet))
        other=0.
        for i,c in enumerate(d.contact):
            a,b=c.geom
            if a in self.surfaces:idb=b
            elif b in self.surfaces:idb=a
            else:continue
            mj.mj_contactForce(self.model,d,i,self.buf)
            if idb in self.map:force[self.map[idb]]+=max(0.,self.buf[0])
            else:other+=max(0.,self.buf[0])
        return force,other
    def sample(self):
        d=self.data
        C=d.subtree_com[self.body]
        R=d.xmat[self.body].reshape(3,3)
        yaw=angle(R)
        # Angle of trunk Z to its nominal direction allowing free yaw
        b=yaw-angle(self.initial_R)
        c,s=np.cos(b),np.sin(b)
        x,y,z=self.initial_R[:,2]
        tilt=np.arccos(np.clip(np.dot([x*c-y*s,x*s+y*c,z],R[:,2]),-1,1))
        loads,other=self.loads()
        return C.copy(),yaw,tilt,loads,other,d.site_xpos[self.sites].copy()
    def advance(self,residual=None):
        m,d=self.model,self.data
        case=self.trial
        tick=self.step_i
        t=tick*INTERVAL
        vx,w=case.command(t)
        target=self.u0 if self.pilot is None else np.asarray(self.pilot.act(d,t,vx,w))
        if case.noise_deg>0:
            if tick%5==0:self.noise=np.radians(case.noise_deg)*self.rng.uniform(-1,1,12)[:m.nu]
            target=target+self.noise
        if residual is not None:target=target+residual
        if not np.isfinite(target).all() or target.shape!=(m.nu,):raise ValueError('nonfinite/wrong target')
        u=np.clip(np.clip(target,self.lo,self.hi),self.last-SLEW,self.last+SLEW)
        if case.push and round(case.at/INTERVAL)<=tick<round(case.at/INTERVAL)+5:
            d.xfrc_applied[self.body,1]=self.mass*case.push/.1
        else:d.xfrc_applied[self.body,1]=0.
        tau=np.empty((N,m.nu));speed=np.empty_like(tau)
        d.ctrl[:]=self.last if case.lag else u
        for k in range(N):
            if case.lag and k==case.lag:d.ctrl[:]=u
            mj.mj_step(m,d)
            tau[k]=d.actuator_force
            speed[k]=d.qvel[6:]
        self.last=u
        self.step_i+=1
        return tau,speed,u,(vx,w)

def longest(run):
    starts=np.diff(np.r_[False,run,False].astype(int))
    return int(np.max(np.flatnonzero(starts==-1)-np.flatnonzero(starts==1),initial=0))

def steps(h,initial):
    # Two consecutive unloaded samples, with vertical clearance and horizontal movement.
    events=[]
    for side in range(h['loads'].shape[1]):
        off=h['loads'][:,side]<1.
        edges=np.diff(np.r_[False,off,False].astype(int))
        for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
            if a<2 or b-a<2 or b>=len(off):continue
            path=h['feet'][a-1:b+1,side]
            rise=float(path[:,2].max()-initial[side,2])
            delta=path[-1,:2]-path[0,:2]
            yaw=h['yaw'][a]
            along=float(delta@[np.cos(yaw),np.sin(yaw)])
            if rise>=.0015 and along>=.004:
                events.append(dict(foot=side,landing_s=float(h['t'][b]),forward_mm=along*1e3,rise_mm=rise*1e3))
    return sorted(events,key=lambda x:x['landing_s'])

def run(world,case,keep=None):
    assert case.step_mm==world.step_mm and case.extra_g==world.extra_g
    world.reset(case)
    m,d=world.model,world.data
    logs={x:[] for x in ('t','qpos','com','yaw','tilt','loads','other','feet','ctrl','command')}
    torques=[];rates=[]
    def save(u,cmd):
        for name,val in zip(logs,[world.step_i*INTERVAL,d.qpos.copy(),*world.sample(),u,cmd]):
            logs[name].append(val)
    save(world.u0,(0.,0.))
    reason='timeout'
    for it in range(round(case.seconds/INTERVAL)):
        tau,speed,u,cmd=world.advance()
        torques.append(tau);rates.append(speed)
        save(u,cmd)
        if logs['tilt'][-1]>np.pi/4:reason='tilt'
        if logs['com'][-1][2]<.7*world.initial_com[2]:reason='height'
        if logs['other'][-1]>1.:reason='body_ground'
        if np.any(d.warning.number) or abs(d.time-logs['t'][-1])>1e-6:reason='sim_error'
        if reason!='timeout':break
    h={k:np.asarray(x) for k,x in logs.items()}
    tau=np.asarray(torques)
    h['tau']=np.vstack([np.zeros(m.nu),np.max(abs(tau),axis=1)])
    h['yaw']=np.unwrap(h['yaw'])-h['yaw'][0]
    h['goal_yaw']=np.cumsum(h['command'][:,1]*INTERVAL)
    angle_err=h['yaw']-h['goal_yaw']
    c=np.cos(h['goal_yaw']);s=np.sin(h['goal_yaw'])
    dx=np.diff(h['com'][:,:2],axis=0,prepend=h['com'][:1,:2])
    forward=np.cumsum(c*dx[:,0]+s*dx[:,1]);side=np.cumsum(-s*dx[:,0]+c*dx[:,1])
    h['goal_xy']=np.cumsum(np.column_stack((c,s))*h['command'][:,0,None]*INTERVAL,axis=0)
    end=h['t'][-1]
    h['along']=forward;h['cross']=side
    if keep is not None:np.savez_compressed(keep,**h,applied_ms=tau.astype(np.float32))
    ev=steps(h,world.initial_feet)
    total=[sum(int(e['foot']==i) for e in ev) for i in range(len(world.feet))]
    raw=tau.reshape(-1,m.nu)
    vel=np.asarray(rates).reshape(-1,m.nu)
    sat=abs(raw)>=world.cap-1.e-6
    rms=np.sqrt((raw**2).mean(0))
    rates=100*sat.mean(0)
    worst=np.argmax(rms)
    idx=np.argmin(abs(h['t']-min(2,end/2)))
    cruise=(forward[-1]-forward[idx])/(end-h['t'][idx]) if end>h['t'][idx] else 0.
    walked=case.speed>0
    goal=(case.seconds-(3. if case.stop else 0.))*case.speed
    finish=reason=='timeout'
    reached=finish and (.8*goal<=forward[-1]<=1.2*goal if walked else np.linalg.norm(dx.sum(0))<.02)
    balanced=np.max(abs(angle_err))<=np.deg2rad(30) and abs(side[-1])<=.2
    is_walking=min(total)>=4 if walked else True
    turn_ok=(not case.turn) or (abs(angle_err[-1])<=np.deg2rad(15))
    stop_drift=None
    if case.stop and end>=8.:
        stop_drift=float(np.linalg.norm(h['com'][400,:2]-h['com'][275,:2]))
    stop_ok=not case.stop or (stop_drift is not None and stop_drift<.045)
    q=h['qpos'][:,world.qa]
    excess=np.maximum(0.,np.maximum(world.limits[:,0]-q,q-world.limits[:,1]))
    summary=dict(outside_walk_samples=int(np.any(excess>1e-8,axis=1).sum()),
        outside_walk_max_deg=np.degrees(excess.max(0)).tolist(),config=asdict(case),kind=world.kind,mass_kg=world.mass,initial_com_m=world.initial_com.tolist(),
        reason=reason,seconds=end,completed=finish,pass_task=bool(reached and balanced and is_walking and turn_ok and stop_ok),
        progress_ok=bool(reached),path_ok=bool(balanced),footfalls_ok=bool(is_walking),turn_ok=bool(turn_ok),stop_ok=bool(stop_ok),
        standstill_drift_m=stop_drift,dx_m=dx[:,0].sum(),dy_m=dx[:,1].sum(),along_m=forward[-1],
        cross_m=side[-1],avg_m_s=forward[-1]/end,cruise_m_s=cruise,peak_tilt_deg=np.degrees(max(h['tilt'])),
        yaw_deg=np.degrees(h['yaw'][-1]),goal_yaw_deg=np.degrees(h['goal_yaw'][-1]),
        peak_heading_error_deg=np.degrees(np.max(abs(angle_err))),feet=world.feet,forward_swings=total,
        ctrl_rate_deg_s=np.degrees(np.max(abs(np.diff(h['ctrl'],axis=0))))/INTERVAL,
        max_ground_N=h['loads'].max(0).tolist(),max_other_ground_N=float(h['other'].max()),
        order=world.order,cap_Nm=world.cap,peak_Nm=np.max(abs(raw),0).tolist(),rms_Nm=rms.tolist(),
        cap_percent=rates.tolist(),continuous_cap_ms=[longest(row) for row in sat.T],
        qspeed_abs_rad_s=np.max(abs(vel),0).tolist(),fast_motoring_pct=(100*((raw*vel>0)&(abs(vel)>5.10)).mean(0)).tolist(),
        max_rms_axis=world.order[worst],max_rms_Nm=rms[worst],max_rms_ratio=rms[worst]/world.cap,
        most_limited_axis=world.order[np.argmax(rates)],max_limiting_pct=rates.max(),any_limiting_pct=100*sat.any(1).mean(),
        mean_sum_tau_sq_Nm2=float(np.sum(rms**2)),max_joint_overshoot_deg=float(np.degrees(np.max(np.maximum(0,np.maximum(
        m.jnt_range[world.j,0]-h['qpos'][:,world.qa],h['qpos'][:,world.qa]-m.jnt_range[world.j,1]))))),
        peak_speed_command_m_s=float(h['command'][:,0].max()))
    return summary,ev

_CACHED={}
def single(task):
    kind,name,folder=task
    test=TESTS[name]
    if test.step_mm or test.extra_g:
        world=World(kind,test.step_mm,test.extra_g)
    else:
        if kind not in _CACHED:_CACHED[kind]=World(kind)
        world=_CACHED[kind]
    here=Path(folder)/kind;here.mkdir(exist_ok=True,parents=True)
    keep=name in ('walk','turn','turn_r','fast','stand','stop','push','push_r','slow')
    r,ev=run(world,TESTS[name],here/(name+'.npz') if keep else None)
    r.update(name=name,version=mj.__version__,files={f:sha(ROOT/kind/f) for f in ('scene.xml','pilot.py','gait.json') if (ROOT/kind/f).is_file()})
    write(here/(name+'.json'),r)
    if keep:write(here/(name+'_swings.json'),ev)
    return kind,name,r

def show(kind,name,r):
    print(f"{kind:6s} {name:11s} {int(r['pass_task'])} {r['seconds']:5.2f}s {r['along_m']:+.3f}m cross {r['cross_m']:+.3f} yaw {r['yaw_deg']:+5.1f}° tilt {r['peak_tilt_deg']:4.1f}° rms {r['max_rms_Nm']:.3f} limited {r['max_limiting_pct']:5.2f}% swings {r['forward_swings']}",flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--kind',nargs='+',choices=['biped','quad'],default=['biped','quad'])
    p.add_argument('--cases',nargs='+',choices=list(TESTS),default=list(TESTS))
    p.add_argument('--jobs',type=int,default=4)
    p.add_argument('--out',type=Path,default=ROOT/'results')
    args=p.parse_args()
    tasks=[(k,n,str(args.out)) for n in args.cases for k in args.kind]
    if args.jobs==1:
        for task in tasks:show(*single(task))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            for outcome in pool.map(single,tasks):show(*outcome)
