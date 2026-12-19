"""Simulation-only supervisor. The intentionally isolated get-up teachers are never loaded."""
from pathlib import Path
import json
import numpy as np
import mujoco as mj
from walk.policy import Walk
from hop.policy import Hop
from recovery.brake import Reflex,gravity,DEG
D=Path(__file__).resolve().parent
class Duck:
    period=.020
    def __init__(self,m,ppo=False):
        self.walk=Walk(m,zero=not ppo)
        self.hop=Hop(m);self.reflex=Reflex(m)
        self.c=m.key_ctrl[0].copy();self.up=gravity(m.key_qpos[0,3:7])
        self.m=m;self.lo,self.hi=m.actuator_ctrlrange.T.copy()
        self.sole=np.zeros(m.ngeom,dtype=int)
        for i in range(m.ngeom):
            n=m.geom(i).name
            if '_sole_' in n:self.sole[i]=1 if n.startswith('left') else 2
        self.ground=m.geom('ground').id
        self.braces={k:self.c+np.array(v['x'])*DEG for k,v in json.loads((D/'recovery/brace.json').read_text()).items()}
        self.mode=None
    def reset(self,d):
        self.mode='stand';self.n=0;self.stable=0;self.quiet=0;self.prev=d.ctrl.copy()
        self.request='stand';self.events=[];self.frame=0;self.fall=None;self.down=None
    def switch(self,mode,d):
        if self.mode==mode:return
        self.events.append((self.frame,mode))
        self.mode=mode;self.n=0;self.stable=0
        if mode in ('walk','hop','reflex'):getattr(self,mode).reset(d)
    def balanced(self,d):
        if gravity(d.qpos[3:7])@self.up<np.cos(5*DEG) or abs(d.qpos[2]-.2033)>.012 or np.linalg.norm(d.qvel[:3])>.06 or np.linalg.norm(d.qvel[3:6])>.42:return False
        loads=np.zeros(3);f=np.zeros(6)
        for i,g in enumerate(d.contact.geom):
            if self.ground in g:
                mj.mj_contactForce(self.m,d,i,f)
                loads[self.sole[int(g.sum())-self.ground]]+=f[0]
        return min(loads[1:])>3. and loads[0]<1.
    def act(self,d,request=None):
        """One command per 20 ms. Pass 'stand', 'walk' or 'hop' as an edge, then None."""
        if self.mode is None:self.reset(d)
        if request is not None and request not in ('stand','walk','hop'):raise ValueError(request)
        if request is not None and self.mode in ('stand','walk','settle'):self.request=request
        up=gravity(d.qpos[3:7]);pitch=np.arctan2(-up[0],up[2])/DEG+12.7
        roll=np.arcsin(np.clip(up[1],-1,1))/DEG
        if self.mode not in ('brace','wait','down'):
            if abs(roll)>34 or abs(pitch)>23 or up[2]<0:
                self.request='stand'
                self.fall=('fl' if roll<0 else 'fr') if abs(roll)>34 and abs(up[1])>abs(up[0]) else ('ff' if pitch>0 else 'fb')
                self.switch('wait' if self.frame==0 and self.up@up<.40 else 'brace',d)
            elif self.mode in ('stand','walk','settle') and (abs(pitch)>7 or (self.mode=='stand' and (abs(d.qvel[4])>.45 or abs(d.qvel[0])>.18))):
                self.request='stand';self.switch('reflex',d)
        if self.mode=='stand' and self.stable>=20 and self.request!='stand':
            self.switch(self.request,d)
        if self.mode=='walk' and self.request!='walk':
            self.switch('settle',d)
        goal=self.c
        if self.mode=='walk':goal=self.walk.act(d)
        elif self.mode=='hop':
            goal=self.hop.act(d)
            if self.hop.done:
                self.request='stand';self.switch('settle',d)
        elif self.mode=='reflex':
            goal=self.reflex.act(d)
            if self.n>=64:self.switch('settle',d)
        elif self.mode=='brace':
            goal=self.braces[self.fall]
            if self.n>=24:self.switch('wait',d)
        if self.mode=='wait':
            self.quiet=self.quiet+1 if np.linalg.norm(d.qvel[3:6])<.25 else 0
            if self.n>=55 and self.quiet>=12 or self.n>=140:
                self.down=('left' if up[1]<0 else 'right') if abs(up[1])>.61 else ('prone' if up[0]<0 else 'back')
                if self.stable>=15:self.switch('stand',d)
                else:self.switch('down',d)
        if self.mode in ('settle','stand','wait'):
            self.stable=self.stable+1 if self.balanced(d) else 0
            if self.mode=='settle' and self.stable>=20:self.switch('stand',d)
        self.n+=1;self.frame+=1
        self.prev=np.clip(self.prev+np.clip(goal-self.prev,-2.4*DEG,2.4*DEG),self.lo,self.hi)
        return self.prev.copy()
