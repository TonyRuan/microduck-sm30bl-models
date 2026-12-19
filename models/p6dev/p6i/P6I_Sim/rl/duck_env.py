"""Gymnasium for the P6I seat robot, no hardware interface."""
from pathlib import Path
import sys
import gymnasium as gym
import numpy as np
import mujoco as mj

R1=Path(__file__).resolve().parent.parent
ROOT=R1/"P6"
sys.path.insert(0,str(R1))
sys.path.insert(0,str(ROOT))
from probe.seat import apparatus, support, indexes
from core import (setup, read, Walk, fwd, metrics, limit, contactmap,
                  POSES, LIMIT, SPEED, RAD)

ENTRIES=tuple(POSES)
LIMIT_ROW=int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)

class DuckEnv(gym.Env):
    """One 50 Hz action per 20 physics steps. Pure control or residual control."""
    metadata={"render_modes":[]}

    def __init__(self,task="walk",reference=True,randomize=False,
                 seconds=18.5,residual_deg=6.,seat=True,knee_model="strict"):
        if not seat:raise ValueError("P6I requires the seat model")
        if knee_model not in ("strict","replay"):raise ValueError("Select strict or replay knee model")
        self.knee_model=knee_model
        self.seat=True
        if task not in ("walk","getup",*ENTRIES):
            raise ValueError("Choose walk, getup or one of "+str(ENTRIES))
        if not np.isfinite(seconds) or seconds<.02 or not 0<residual_deg<=30:
            raise ValueError("Invalid horizon or action scale")
        self.task=task
        self.reference=reference
        self.randomize=randomize
        self.horizon=round(50*seconds)
        self.scale=residual_deg*RAD
        self.action_space=gym.spaces.Box(-1.,1.,(15,),np.float32)
        self.observation_space=gym.spaces.Box(-10.,10.,(77,),np.float32)
        self.models={}
        self.finished=True

    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        rng=self.np_random
        o=dict(options or {})
        entry=o.pop("entry",None)
        if self.task=="getup":
            self.entry=entry if entry is not None else str(rng.choice(ENTRIES))
            if self.entry not in ENTRIES: raise ValueError("Unknown fall entry")
        else:
            if entry is not None and entry!=self.task: raise ValueError("Use task='getup' to choose any fall entry")
            self.entry=self.task
        self.walk=self.entry=="walk"
        cfg=dict(grams=235,mu=.75,ratio=1.,lag=0,pitch=0.,roll=0.)
        if self.randomize:
            cfg.update(grams=int(rng.choice([200,225,235,250,275,300])),
                       mu=float(rng.uniform(.55,.9)),ratio=float(rng.uniform(.9,1)),
                       lag=int(rng.integers(0,8)))
            if not self.walk:
                cfg.update(pitch=float(rng.uniform(-2,2)),roll=float(rng.uniform(-2,2)))
        if set(o)-set(cfg):raise ValueError("Unsupported reset options")
        cfg.update(o)
        if not (all(np.isfinite(list(cfg.values()))) and
                cfg['grams'] in range(200,301) and .1<=cfg['mu']<=1.5 and
                .1<=cfg['ratio']<=1 and cfg['lag'] in range(20)):
            raise ValueError("Invalid battery mass, friction, torque scale or delay")
        if self.walk and (cfg['pitch'] or cfg['roll']):raise ValueError("Tilt offsets apply to fall entries")
        g=int(cfg["grams"])
        if g not in self.models:
            if len(self.models)>=6:self.models.pop(next(iter(self.models)))
            model=apparatus(dict(g=g))
            if self.knee_model=="strict":
                # A remote numerical guard cannot contribute to a valid trajectory.
                # Reject at the original CAD boundary. The command envelope is unchanged in XML.
                model.jnt_range[[4,14]]+=np.array([-6.,6.])*RAD
            self.models[g]=model
        m=self.m=self.models[g]
        m.actuator_forcerange[:]=[-LIMIT,LIMIT]
        m.geom_friction[m.geom_contype!=0,0]=cfg["mu"]
        self.cap=LIMIT*cfg["ratio"]
        self.lag=int(cfg["lag"])
        self.cfg=cfg
        self.groups=contactmap(m)-1
        self.ground=m.geom("ground").id
        bounds=m.jnt_range[1:].copy()
        bounds[2,0]=-54*RAD
        bounds[12,1]=54*RAD
        bounds[5,0]=-55*RAD
        bounds[[3,13]]=np.array([[-86.,50.],[-50.,86.]])*RAD
        self.knee_bounds=bounds[[3,13]]
        self.mid=bounds.mean(1)
        self.span=np.ptp(bounds,axis=1)*.5
        d=self.d=setup(m,"stand" if self.walk else self.entry,cfg["pitch"],cfg["roll"])
        self.tick=self.held=0
        self.finished=False
        self.start_x=float(d.qpos[0])
        self.contact=np.zeros(5)
        self.last=np.zeros(15)
        self.pi=None
        if self.reference:
            if self.walk:self.pi=Walk(m,read(ROOT/"simulation/balance.gait.json"))
            else:
                from recovery import Controller
                self.pi=Controller(m,d)
        self._next()
        return self._obs(),dict(entry=self.entry,parameters=self.cfg.copy())

    def _next(self):
        if not self.reference:
            self.target=self.d.ctrl.copy()
            self.phase="direct"
        elif not self.walk:
            u,self.phase=self.pi.act(self.d)
            self.target=np.asarray(u,dtype=float).copy()
        elif self.tick<80:
            a=min(1.,(self.tick+1)/50)
            self.target=self.m.key_ctrl[0]+(self.pi.goal-self.m.key_ctrl[0])*a*a*(3-2*a)
            self.phase="prepare"
        else:
            if self.tick==80:self.pi.reset(self.d)
            self.target=self.pi.act(self.d).copy()
            self.phase="walk"

    def _obs(self):
        d=self.d
        R=np.empty(9)
        mj.mju_quat2Mat(R,d.qpos[3:7])
        x=np.concatenate([R[6:],d.qvel[3:6]/5,R.reshape(3,3).T@d.qvel[:3],
                          (d.qpos[7:]-self.mid)/self.span,d.qvel[6:]/SPEED,
                          (d.ctrl-self.mid)/self.span,(self.target-self.mid)/self.span,
                          self.contact/35,[d.qpos[2]/.2,self.tick/self.horizon,float(self.walk)]])
        return np.clip(x,-10.,10.).astype(np.float32)

    def step(self,action):
        if self.finished:raise gym.error.ResetNeeded("Call reset() before step()")
        a=np.asarray(action,dtype=float)
        if a.shape!=(15,) or not np.isfinite(a).all() or abs(a).max()>1:
            raise ValueError("Expected a finite normalized 15-axis action")
        m,d=self.m,self.d
        phase=self.phase
        u=np.clip(self.target+a*self.scale,*m.actuator_ctrlrange.T)
        if self.knee_model=="strict":
            u[[3,13]]=np.clip(u[[3,13]],*self.knee_bounds.T)
        x0=d.qpos[:3].copy()
        e0=metrics(m,d)[0]
        ft=np.empty(6)
        contact=np.zeros((20,5))
        stops=np.zeros((20,15))
        torque=np.empty((20,15))
        v=np.empty((20,15))
        invalid=False
        knee_overrun=0.
        # Use both signs of the physical bilateral joint limits. The controller
        # remains free to use the full range. No torque is added at the edge.
        knee_clearance_angle=-180.
        for j in range(20):
            if j==self.lag:d.ctrl[:]=u
            v[j]=d.qvel[6:]
            limit(m,d,self.cap)
            stops[j,indexes]=support({},d)
            mj.mj_step(m,d)
            if (d.qpos[9]<-54.578*RAD or d.qpos[19]>54.578*RAD or d.qpos[12]<-56.948*RAD):invalid=True
            left,right=d.qpos[10]/RAD,-d.qpos[20]/RAD
            knee_clearance_angle=max(knee_clearance_angle,left,right)
            knee_overrun=max(knee_overrun,left-50.,right-50.,-86.-left,-86.-right)
            if knee_clearance_angle>=51.5292518:invalid=True
            torque[j]=d.actuator_force
            for row in np.flatnonzero(d.efc_type==LIMIT_ROW):
                k=d.efc_id[row]
                if k>=1:stops[j,k-1]=abs(d.efc_force[row])
            for b,(s,t) in enumerate(d.contact.geom):
                if s!=self.ground and t!=self.ground:continue
                mj.mj_contactForce(m,d,b,ft)
                contact[j,self.groups[t if s==self.ground else s]]+=ft[0]
        other_contact=invalid
        knee_violation=bool(knee_overrun>.01)
        if self.knee_model=="strict" and knee_violation:invalid=True
        self.tick+=1
        self.contact=contact.mean(0)
        err,height,lin,ang=metrics(m,d)
        stable=(err<.0872 and abs(height-m.key_qpos[0,2])<.012 and lin<.06 and ang<.45
                and np.all(contact[-1,:2]>3) and contact[-1,2:].sum()<1.)
        self.held=self.held+1 if stable else 0
        success=not self.walk and self.held>=50 and not invalid
        failed=self.walk and (height<.145 or err>.75)
        terminated=bool(success or failed or invalid)
        truncated=not terminated and self.tick>=self.horizon
        self.finished=terminated or truncated
        head=float(contact[:,2].max())
        neck=float(stops[:,5].max())
        stop=float(stops.max())
        delta=(d.qpos[:3]-x0)/.02
        if self.walk:
            speed=0. if self.tick<=80 else .077
            motion=np.exp(-((delta[0]-speed)/.16)**2-(delta[1]/.18)**2)
            reward=motion+.45*np.exp(-8*err**2)+np.clip(delta[0],-.15,.15)*2-8*failed
        else:
            progress=2*(e0-err)+5*(height-x0[2])
            reward=progress+.18*np.exp(-4*err**2)+.25*stable+60*success-.035
        # Distinguish torque saturation from joint-limit reaction in training.
        directional=np.minimum(self.cap,LIMIT*np.clip(3.*(1.-np.sign(torque)*v/SPEED),.0001,1.))
        capped=np.abs(torque)>=directional-1.e-6
        duty=capped.mean(axis=0)
        costs=dict(knee_overrun=.24*knee_overrun, saturation=.08*duty.mean()+.08*duty[5],
                   limit=.20*stop+.45*neck+.30*np.mean(stops[:,5]>.01),
                   impact=.002*head+.004*self.contact[2],
                   speed=.08*max(0.,float(abs(v).max())-SPEED),
                   effort=.10*np.mean((torque/LIMIT)**2),
                   smooth=.03*np.mean((a-self.last)**2))
        self.last=a.copy()
        reward=float(reward-sum(costs.values())-25*invalid)
        if not self.finished:self._next()
        info=dict(entry=self.entry,secondary_contact=other_contact,knee_violation=knee_violation,knee_model=self.knee_model,phase=phase,success=bool(success),
                  knee_overrun_deg=float(knee_overrun),knee_reaction_Nm=float(stops[:,[3,13]].max()),
                  knee_F01_limit_reached=bool(knee_clearance_angle>=51.5292518),
                  torque_rms_Nm=np.sqrt(np.mean(torque**2,axis=0)),saturation_fraction=duty,
                  stable_ticks=self.held,head_N=head,neck_stop_Nm=neck,stop_Nm=stop,
                  max_speed=float(abs(v).max()),costs={k:float(z)for k,z in costs.items()},
                  forward_m=float(d.qpos[0]-self.start_x))
        return self._obs(),reward,terminated,truncated,info
