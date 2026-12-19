"""P3 residual PPO inference. No device I/O. No PyTorch required."""
from pathlib import Path
import numpy as np
if __package__:
    from . import reference
else:
    import reference
D=Path(__file__).resolve().parent
S=D.parent/'simulation'
DEG=np.pi/180
STRIDE=5
OBS=12
ACT=2
SCALE=np.array([1.05,.24])

def load(path):
    with np.load(path,allow_pickle=False) as f:
        return tuple(f[k].copy() for k in ('w1','b1','w2','b2'))

def mean(net,obs):
    w1,b1,w2,b2=net
    return np.tanh(w1@obs+b1)@w2.T+b2

class _LocalFrame:
    """Present headings and centroid coordinates in the yaw frame at takeover."""
    def __init__(self,d,body,yaw):
        self.body=body
        c,s=np.cos(yaw),np.sin(yaw)
        self.world_to_start=np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])
        self.xmat=np.zeros_like(d.xmat)
        self.subtree_com=np.zeros_like(d.subtree_com)
    def update(self,d):
        b=self.body
        self.xmat[b]=(self.world_to_start@d.xmat[b].reshape(3,3)).ravel()
        self.subtree_com[b]=self.world_to_start@d.subtree_com[b]
        # MuJoCo free-joint angular velocity is in body axes.
        self.qvel=d.qvel
        self.ctrl=d.ctrl
        return self

class Walk:
    """Reset on any settled standing state. act() returns absolute radian targets every 20 ms."""
    def __init__(self,m,weights=None,*,zero=False):
        self.ref=reference.TrimPolicy(m,S/'tuned.json')
        self.m=m
        self.net=None if zero else load(weights if weights is not None else D/'weights.npz')
        self.par=self.ref.p.copy()
        self.id=m.body('torso').id
        assert m.nu==15 and self.ref.physics_steps==20 and np.isclose(self.par[0],.34)
        self.ready=False
    def reset(self,d):
        self.ref.p[:]=self.par
        self.heading0=float(np.arctan2(d.xmat[self.id,3],d.xmat[self.id,0]))
        self.frame=_LocalFrame(d,self.id,self.heading0) if self.heading0!=0. else None
        if self.frame is not None:d=self.frame.update(d)
        self.ref.reset(d)
        self.n=0;self.ready=True
        self.a=np.zeros(2);self.filtered=np.zeros(2)
        self.buf=np.zeros((17,5));self.prev_yaw=0.
        self.start_y=float(d.subtree_com[self.id,1])
        self.yaw_memory=0.
    def observe(self,d):
        """Features are causal. All moving averages use one 340 ms gait cycle."""
        if self.frame is not None:d=self.frame.update(d)
        R=d.xmat[self.id].reshape(3,3)
        yaw=np.arctan2(R[1,0],R[0,0])
        self.buf[self.n%17]=[yaw,d.subtree_com[self.id,1]-self.start_y,
                           np.arcsin(np.clip(-R[2,0],-1.,1.))+12.7*DEG,R[2,1],self.ref.vx]
        if self.n%STRIDE:return None
        yaw,dy,pitch,roll,vx=self.buf.mean(axis=0)
        self.yaw_memory=.988*self.yaw_memory+.1*yaw
        phase=self.n*2*np.pi/17
        obs=np.array([yaw/.05,dy/.022,self.yaw_memory/.11,(yaw-self.prev_yaw)/.018,
                      pitch/.045,roll/.035,(vx-.083)/.05,
                      self.filtered[0],self.filtered[1],np.cos(phase),np.sin(phase),
                      min(self.n/65,1.)],np.float32)
        self.prev_yaw=yaw
        return np.clip(obs,-4.,4.)
    def target(self,d,action=None):
        if action is not None:self.a=np.tanh(np.asarray(action,dtype=float))
        self.filtered+=.14*(self.a-self.filtered)
        self.ref.p[28],self.ref.p[7]=self.par[[28,7]]+SCALE*self.filtered
        self.n+=1
        return self.ref.act(d if self.frame is None else self.frame.update(d))
    def act(self,d):
        if not self.ready:self.reset(d)
        obs=self.observe(d)
        action=None if obs is None or self.net is None else mean(self.net,obs)
        return self.target(d,action)
