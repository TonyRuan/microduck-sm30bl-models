"""Feedback-controlled periodic walking driven by the 15 original position actuators."""
import json
from pathlib import Path

import numpy as np

DEG=np.pi/180


class TrimPolicy:
    """One action at 50 Hz. Call after stand-key reset, before the control period is integrated."""
    def __init__(self, model, params=None):
        self.model=model
        self.key=model.key("stand").id
        self.ctrl_ref=model.key_ctrl[self.key].copy()
        joints=model.actuator_trnid[:,0]
        self.preload=self.ctrl_ref-model.key_qpos[self.key,model.jnt_qposadr[joints]]
        self.lower,self.upper=model.jnt_range[joints].T
        self.torso=model.body("torso").id
        path=Path(params) if params is not None else Path(__file__).with_name("tuned.json")
        with path.open() as f: self.p=np.array(json.load(f)["parameters"],float)
        self.pitch_trim=12.7
        self.integral_gain=float(json.loads(path.read_text()).get("integral_gain",0.))
        self.dt=0.02
        self.t=0.
        self.vx=0.
        self.lastx=None
        self.physics_steps=round(self.dt/model.opt.timestep)
        if self.physics_steps<1 or not np.isclose(self.physics_steps*model.opt.timestep,self.dt):
            raise ValueError("The physics step must evenly divide the 0.020 s walking-control period.")

    def reset(self, data):
        self.t=0.; self.vx=0.; self.heading_deg=0.; self.cumulative=0.
        self.lastx=float(data.subtree_com[self.torso,0])

    def act(self, data):
        if self.lastx is None: self.reset(data)
        p=self.p
        if self.integral_gain:
            p=p.copy()
            self.cumulative+=self.heading_deg*self.dt
            p[28]-=np.clip(self.integral_gain*self.cumulative,-.58,.58)
        x=float(data.subtree_com[self.torso,0])
        if self.t>0:
            self.vx=.7*self.vx+.3*(x-self.lastx)/self.dt
        self.lastx=x
        phi=2*np.pi*self.t/np.clip(p[0],.32,1.30)
        rise=min(self.t/max(p[1],.12),1.)
        rise=rise*rise*(3-2*rise)
        s,c=np.sin(phi),np.cos(phi)
        rot=data.xmat[self.torso].reshape(3,3)
        pitch=np.arcsin(np.clip(-rot[2,0],-1.,1.))+self.pitch_trim*DEG
        roll=np.arctan2(rot[2,1],rot[2,2])
        yaw=np.arctan2(rot[1,0],rot[0,0])
        if len(p)==33:
            # Slowly steer by a bounded side-to-side knee bias in degrees.
            self.heading_deg+=p[31]*(yaw*(180/np.pi)-self.heading_deg)
            raw=p; p=raw[:30].copy()
            p[28]-=np.clip(self.heading_deg*raw[30],-raw[32],raw[32])
        target=self.ctrl_ref.copy()
        common_roll=p[2]*s+p[3]*c+p[4]*roll/DEG+p[5]*data.qvel[3]/DEG
        for i,side in ((0,1),(10,-1)):
            u=side*s;v=side*c;lift=max(u,0.)
            target[i]+=DEG*rise*(side*p[20]-p[21]*yaw/DEG+side*(p[22]*s+p[23]*c))
            target[i+1]+=DEG*rise*(side*p[6]+common_roll)
            target[i+2]+=side*DEG*rise*(p[7]+p[8]*u+p[9]*v+p[10]*lift+p[24]*pitch/DEG)
            target[i+3]+=side*DEG*rise*(p[11]+p[12]*u+p[13]*v+p[14]*lift)
            target[i+4]+=side*DEG*rise*(p[15]+p[16]*u+p[17]*v+p[18]*pitch/DEG+p[19]*data.qvel[4]/DEG+p[25]*self.vx)
        # Static trims are applied in the local joint coordinate. The two sides have opposite
        # pitch axes, so an equal offset in joint coordinates compensates a side-to-side bias.
        if len(p)==30:
            for i in (0,10):
                target[i:i+4]+=DEG*rise*p[[27,26,29,28]]
        ulimit=self.model.actuator_ctrlrange
        target=np.clip(target-self.preload,self.lower,self.upper)+self.preload
        target=np.clip(target,ulimit[:,0],ulimit[:,1])
        self.t+=self.dt
        return data.ctrl+np.clip(target-data.ctrl,-120*DEG*self.dt,120*DEG*self.dt)
