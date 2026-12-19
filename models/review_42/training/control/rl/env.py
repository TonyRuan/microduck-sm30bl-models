"""Residual walking RL on the CAD-derived, floating, torque-limited MuJoCo model."""
from pathlib import Path
import sys
import json

import gymnasium as gym
from gymnasium import spaces
import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from learning.policy import WavePolicy
from verify_walk import sole_vertices


class MicroDuckWalkEnv(gym.Env):
    """One 15D [-1,1] residual action per 20 ms, bounded in joint target radians."""
    metadata = {"render_modes": []}

    def __init__(self, *, scene=None, parameters=None, seconds=6., speed=.08,
                 cad_guard=False, randomize=True, teacher=True, residual_deg=.65, walk_limits=True):
        super().__init__()
        self.scene = Path(scene or ROOT/"model/scene.xml").resolve()
        self.parameters = Path(parameters or ROOT/"learning/parameters.json").resolve()
        if not (np.isfinite(seconds) and seconds >= .04 and np.isfinite(speed) and 0 <= speed <= .2):
            raise ValueError("seconds must be >= .04, speed in [0, .2] m/s")
        if not np.isfinite(residual_deg) or not 0 < residual_deg <= 12:
            raise ValueError("residual_deg must be in (0, 12]")
        self.dt = .02
        self.horizon = round(seconds/self.dt)
        self.cmd = float(speed)
        self.randomize = randomize
        self.uses_teacher = teacher
        self.amp = np.radians(residual_deg)
        self.model = m = mj.MjModel.from_xml_path(str(self.scene))
        self.substeps = round(self.dt/m.opt.timestep)
        if self.substeps < 1 or not np.isclose(self.substeps*m.opt.timestep,self.dt):
            raise ValueError("Physical timestep must divide the 20 ms control tick")
        self.data = mj.MjData(m)
        # mj_step integrates qpos/qvel after computing geometry and forces. Recompute
        # the latter on a separate state so observing does not alter solver warm starts.
        self.measurement = mj.MjData(m)
        self.ref = WavePolicy(m,self.parameters)
        self.period = float(np.clip(self.ref.p[0],.32,1.30))
        self.torso = m.body("torso").id
        self.ground = m.geom("ground").id
        self.site_ids = [m.site(s+"_sole").id for s in ("left","right")]
        self.visual = [sole_vertices(m,s) for s in ("left","right")]
        self.foot = {}
        for i in range(m.ngeom):
            name = m.geom(i).name or ""
            for side,s in enumerate(("left","right")):
                if name.startswith(s+"_sole_") or name == s+"_foot_shell":
                    self.foot[i] = side
        joints = m.actuator_trnid[:,0]
        if m.nu!=15 or len(set(joints))!=15 or np.any(m.jnt_type[joints]!=mj.mjtJoint.mjJNT_HINGE) or not np.all(m.actuator_forcelimited):
            raise ValueError("Expected fifteen torque limited position actuators")
        expected=["left_hip_yaw","left_hip_roll","left_hip_pitch","left_knee","left_ankle",
                  "neck_pitch","head_pitch","head_yaw","head_roll","mouth",
                  "right_hip_yaw","right_hip_roll","right_hip_pitch","right_knee","right_ankle"]
        if [m.joint(int(j)).name for j in joints]!=expected:
            raise ValueError("The reference and trained policy require the original actuator order")
        self.walk_limits=bool(walk_limits)
        self.envelope=None
        if self.walk_limits:
            cfg=json.loads((ROOT/'model/walk_limits_deg.json').read_text())
            self.envelope=np.radians([cfg[name] for name in expected])
        self.qa,self.va = m.jnt_qposadr[joints],m.jnt_dofadr[joints]
        self.key = m.key("stand").id
        self.reference = m.key_qpos[self.key,self.qa].copy()
        self.guard = None
        if cad_guard:
            from cad_guard import CadGuard
            self.guard = CadGuard()
            names=[m.joint(int(j)).name for j in joints]
            self.guard_order=[names.index(j) for j in self.guard.joint_names]
        self.weight = m.body_subtreemass[self.torso]*np.linalg.norm(m.opt.gravity)
        self.action_space = spaces.Box(-1.,1.,shape=(15,),dtype=np.float32)
        self.observation_space = spaces.Box(-10.,10.,shape=(80,),dtype=np.float32)
        self.spatial = np.empty((2,6))
        self.buffer = np.empty(6)
        self.ready = False

    def _measure(self):
        m,d = self.model,self.measurement
        mj.mj_copyState(m,self.data,d,mj.mjtState.mjSTATE_INTEGRATION)
        mj.mj_forward(m,d)
        self.clear = np.array([d.geom_xpos[g,2]+np.min(v@d.geom_xmat[g].reshape(3,3)[2]) for g,v in self.visual])
        for s,site in enumerate(self.site_ids):
            mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,site,self.spatial[s],0)
        self.force=np.zeros(2); self.slip=np.zeros(2); self.other=0.
        for i,c in enumerate(d.contact):
            a,b=c.geom
            if self.ground!=a and self.ground!=b:
                continue
            mj.mj_contactForce(m,d,i,self.buffer)
            f=max(0.,self.buffer[0])
            side=self.foot.get(b if self.ground==a else a)
            if side is None:
                self.other+=f
                continue
            r=c.pos-d.site_xpos[self.site_ids[side]]
            wx,wy,wz,vx,vy,_=self.spatial[side]
            self.slip[side]+=f*np.hypot(vx+wy*r[2]-wz*r[1],vy+wz*r[0]-wx*r[2])
            self.force[side]+=f
        self.slip/=np.maximum(self.force,1e-8)
        self.com=d.subtree_com[self.torso].copy()
        self.rot=d.xmat[self.torso].reshape(3,3).copy()
        self.pos=d.site_xpos[self.site_ids].copy()
        self.tilt=float(np.arccos(np.clip(self.rot[:,2]@self.up,-1,1)))
        self.yaw=float(np.arctan2(self.rot[1,0],self.rot[0,0]))
        self.phase=2*np.pi*self.step_count*self.dt/self.period

    def _obs(self):
        d=self.data
        obs=np.r_[[np.sin(self.phase),np.cos(self.phase)], self.rot[2],
                  d.qvel[3:6]/4., self.velocity/.2,
                  [(self.com[1]-self.origin[1])/.10,(self.com[2]-self.origin[2])/.08],
                  [np.sin(self.yaw),np.cos(self.yaw)],self.force/self.weight,self.clear/.015,
                  self.cmd/.10,(d.qpos[self.qa]-self.reference)/.40,d.qvel[self.va]/5.,
                  (d.ctrl-self.ref.ctrl_ref)/.40,self.last_action]
        return np.clip(obs,-10,10).astype(np.float32)

    def _info(self):
        return dict(time_s=self.step_count*self.dt,reason=self.reason,displacement_m=(self.com-self.origin).copy(),
                    speed_x_m_s=float(self.velocity[0]),loads_n=self.force.copy(),clearance_m=self.clear.copy(),
                    loaded_point_slip_m_s=self.slip.copy(),foot_position_m=self.pos.copy(),tilt_rad=self.tilt,
                    yaw_rad=self.yaw,other_contact_n=self.other,peak_torque_nm=float(np.abs(self.measurement.actuator_force).max()),
                    cad_hits=self.cad_hits,reward_terms=dict(self.terms),phase_rad=self.phase,
                    termination_detail=self.termination_detail)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options=options or {}
        if set(options)-{"initial_velocity_xy"}:
            raise ValueError("reset supports initial_velocity_xy")
        d=self.data
        mj.mj_resetDataKeyframe(self.model,d,self.key)
        dv=options.get("initial_velocity_xy",self.np_random.uniform(-.004,.004,2) if self.randomize else [0.,0.])
        if np.shape(dv)!=(2,) or not np.isfinite(dv).all():
            raise ValueError("initial_velocity_xy must be a finite pair in m/s")
        d.qvel[:2]=dv
        self.initial_velocity_xy=d.qvel[:2].copy()
        mj.mj_forward(self.model,d)
        self.ref.reset(d)
        self.step_count=0
        self.origin=d.subtree_com[self.torso].copy()
        self.up=d.xmat[self.torso].reshape(3,3)[:,2].copy()
        self.velocity=np.zeros(3);self.last_action=np.zeros(15)
        self._measure()
        self.air_since=np.full(2,-1);self.air_max=np.zeros(2);self.takeoff_x=self.pos[:,0].copy()
        self.last_land=-1;self.reason=None;self.termination_detail=None;self.cad_hits=[];self.terms={};self.ready=True
        return self._obs(), self._info()

    def _integrate(self, previous):
        mj.mj_step(self.model,self.data,nstep=self.substeps)

    def step(self, action):
        if not self.ready:
            raise gym.error.ResetNeeded("Reset before stepping")
        a=np.asarray(action,dtype=float)
        if a.shape!=(15,) or not np.isfinite(a).all():
            raise ValueError("Expected 15 finite normalized joint residuals")
        a=np.clip(a,-1.,1.)
        m,d=self.model,self.data
        # Keep the fitted reference's original one-physics-step feedback latency.
        teacher=self.ref.act(d) if self.uses_teacher and self.cmd>0 else self.ref.ctrl_ref
        target=np.clip(teacher + a*self.amp - self.ref.preload,self.ref.lower,self.ref.upper)+self.ref.preload
        target=np.clip(target,*m.actuator_ctrlrange.T)
        previous=d.ctrl.copy()
        d.ctrl[:]+=np.clip(target-d.ctrl,-np.radians(120)*self.dt,np.radians(120)*self.dt)
        prev=self.com.copy()
        self._integrate(previous)
        self.step_count+=1
        self._measure()
        self.velocity=.7*self.velocity+.3*(self.com-prev)/self.dt
        foot_lift=0.;step_bonus=0.
        for s in range(2):
            unloaded=self.force[s]<1. and self.force[1-s]>3.
            if unloaded:
                if self.air_since[s]<0:
                    self.air_since[s]=self.step_count
                    self.air_max[s]=0.
                    self.takeoff_x[s]=self.pos[s,0]
                self.air_max[s]=max(self.air_max[s],self.clear[s])
                foot_lift+=np.clip(self.clear[s]/.006,0,1)
            elif self.air_since[s]>=0:
                flight=(self.step_count-self.air_since[s])*self.dt
                advance=self.pos[s,0]-self.takeoff_x[s]
                if (self.force[s]>=1. and flight>=.04 and self.air_max[s]>=.0015 and
                        advance>.001 and self.last_land!=s):
                    step_bonus=min(1.,advance/.012)
                    self.last_land=s
                self.air_since[s]=-1
        load_delta=(self.force[1]-self.force[0])/(self.weight+1e-6)
        # The reference swings the left foot at positive sine, and vice versa.
        rhythm=max(0.,1.-abs(load_delta-np.sin(self.phase)))
        loaded=self.force>3.
        slip=float(self.slip[loaded].mean()) if loaded.any() else 0.
        progress=np.clip(self.velocity[0]/max(.035,self.cmd),-1.4,1.2)
        if self.cmd==0:
            progress=foot_lift=step_bonus=0.
            rhythm=float(loaded.all())
        track=np.exp(-((self.velocity[0]-self.cmd)/.05)**2)
        upright=np.exp(-((self.tilt/.24)**2+(self.yaw/.26)**2))
        self.terms=dict(progress=.21*progress,velocity=.19*track,swing=.21*foot_lift,
                        contact_phase=.10*rhythm,alternating_landing=.60*step_bonus,
                        upright=.16*upright,slip=-.25*min(slip/.06,2.),
                        lateral=-.10*min(abs(self.com[1]-self.origin[1])/.06,2.),
                        residual=-.016*np.mean(a*a)-.018*np.mean((a-self.last_action)**2))
        self.last_action=a.copy()
        self.reason=None
        if self.guard:
            self.cad_hits=self.guard.contacts(d.qpos[self.qa][self.guard_order])
            if self.cad_hits:self.reason="cad_contact"
        if not self.reason:
            if self.tilt>.60:
                self.termination_detail="tilt"
            elif self.com[2]<.72*self.origin[2]:
                self.termination_detail="low_com"
            elif abs(self.yaw)>.75:
                self.termination_detail="heading"
            if self.termination_detail:
                self.reason="fall_or_heading"
            elif self.other>2.:
                self.reason="nonfoot_contact"
        if not self.reason and self.envelope is not None:
            lower,upper=self.envelope.T
            angles=d.qpos[self.qa]
            outside=np.flatnonzero((angles<lower)|(angles>upper))
            if len(outside):
                self.reason="walk_envelope"
                self.termination_detail=m.actuator(int(outside[0])).name
        terminated=self.reason is not None
        truncated=self.step_count>=self.horizon and not terminated
        if truncated:self.reason="time_limit"
        self.ready=not (truncated or terminated)
        reward=float(sum(self.terms.values())-4.*terminated)
        return self._obs(),reward,bool(terminated),bool(truncated),self._info()
