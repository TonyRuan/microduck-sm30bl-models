"""Ten-axis position targets with bilateral stepping and closed-loop steering."""
import json
from pathlib import Path
import numpy as np
DEG=np.pi/180.
DT=.020

class Pilot:
    def __init__(self,model):
        key=model.key('stand').id
        self.ref=model.key_ctrl[key].copy()
        joints=model.actuator_trnid[:,0]
        self.preload=self.ref-model.key_qpos[key,model.jnt_qposadr[joints]]
        self.lower,self.upper=model.jnt_range[joints].T
        self.root=model.body('torso').id
        config=json.loads(Path(__file__).with_name('gait.json').read_text())
        self.walk,self.slow,self.fast,self.steer=[np.array(config[name]) for name in ('parameters','slow','fast','steer')]
        self.gains=self.steer[1:].reshape(5,3)
        self.reset()
    def reset(self):
        self.prev=None
        self.vx=0.
        self.time=0.
        self.amplitude=0.
        self.desired_yaw=0.
        self.p=self.walk
    def act(self,data,t,vx,yaw_rate):
        if t<=1.e-8:
            self.reset()
        # Interpolate calibrated profiles for positive forward speeds. Zero requests a stop.
        if vx>0.:
            dest=self.slow if vx<.08 else self.fast
            w=min(abs(vx-.08)/(.03 if vx<.08 else .04),1.)
            self.p=self.walk+w*(dest-self.walk)
        p=self.p
        R=data.xmat[self.root].reshape(3,3)
        pitch=np.arcsin(np.clip(-R[2,0],-1.,1.))+14*DEG
        roll=np.arctan2(R[2,1],R[2,2])
        yaw=np.arctan2(R[1,0],R[0,0])
        xy=data.subtree_com[self.root,:2].copy()
        if self.prev is not None:
            dx,dy=xy-self.prev
            self.vx=.7*self.vx+.3*(dx*np.cos(yaw)+dy*np.sin(yaw))/DT
        self.prev=xy
        phi=2*np.pi*self.time/np.clip(p[0],.32,1.30)
        s,c=np.sin(phi),np.cos(phi)
        e_yaw=np.clip(np.arctan2(np.sin(yaw-self.desired_yaw),np.cos(yaw-self.desired_yaw)),-.14,.14)
        turn=np.clip(yaw_rate/.15-self.steer[0]*e_yaw,-1.65,1.65)
        a=self.amplitude
        rise=a*a*(3-2*a)
        self.amplitude+=np.clip(float(vx>0)-self.amplitude,-DT/p[1],DT/p[1])
        self.desired_yaw+=yaw_rate*DT
        self.time=self.time+DT if self.amplitude>0. else 0.
        target=self.ref.copy()
        common=p[2]*s+p[3]*c+p[4]*roll/DEG+p[5]*data.qvel[3]/DEG
        for i,side in ((0,1),(5,-1)):
            u=side*s;v=side*c;up=max(0,u)
            target[i]+=DEG*rise*(side*p[20]-p[21]*e_yaw/DEG+side*(p[22]*s+p[23]*c))
            target[i+1]+=DEG*rise*(side*p[6]+common)
            target[i+2]+=side*DEG*rise*(p[7]+p[8]*u+p[9]*v+p[10]*up+p[24]*pitch/DEG)
            target[i+3]+=side*DEG*rise*(p[11]+p[12]*u+p[13]*v+p[14]*up)
            target[i+4]+=side*DEG*rise*(p[15]+p[16]*u+p[17]*v+p[18]*pitch/DEG+p[19]*data.qvel[4]/DEG+p[25]*self.vx)
            target[i:i+5]+=DEG*rise*turn*(self.gains[:,0]+self.gains[:,1]*u+self.gains[:,2]*v)
        return np.clip(target-self.preload,self.lower,self.upper)+self.preload
