"""Post-selection sensor sensitivity. Perturb inputs, never simulator state."""
import types,multiprocessing as mp
import numpy as np
from plant import mj,Plant,domain
from policy import D,Walk,DEG
from evaluate import save,foot

class Estimate:
    """Controlled IMU, angle-reference and odometry errors on a nominal physical plant."""
    def __init__(self,m,d,seed,scale):
        self.rng=np.random.default_rng(seed)
        self.scale=scale
        self.k=0
        self.bias=self.rng.uniform(-1.,1.,3)*np.array([.10,.10,.50])*scale*DEG
        self.drift_yaw=self.rng.uniform(-.06,.06)*scale*DEG
        self.drift_xy=self.rng.uniform(-.0005,.0005,2)*scale
        self.i=m.body('torso').id
        self.readout=types.SimpleNamespace(xmat=d.xmat.copy(),subtree_com=d.subtree_com.copy(),qvel=d.qvel.copy(),ctrl=d.ctrl)
    def get(self,d):
        w=self.readout;i=self.i;rng=self.rng
        a,b,c=self.bias+self.scale*DEG*rng.normal(0.,.035,3)
        c+=self.drift_yaw*(self.k*.02)
        ca,cb,cc=np.cos((a,b,c));sa,sb,sc=np.sin((a,b,c))
        rz=np.array([[cc,-sc,0.],[sc,cc,0.],[0.,0.,1.]])
        rx_ry=np.array([[cb,0.,sb],[sa*sb,ca,-sa*cb],[-ca*sb,sa,ca*cb]])
        w.xmat[i]=(rz@d.xmat[i].reshape(3,3)@rx_ry).ravel()
        w.qvel[3:6]=d.qvel[3:6]+self.scale*rng.normal(0.,.008,3)
        w.subtree_com[i]=d.subtree_com[i]
        w.subtree_com[i,:2]+=self.drift_xy*(self.k*.02)+self.scale*rng.normal(0.,.00025,2)
        self.k+=1
        return w

def run(job):
    who,seed,scale,heading=job
    e=Plant();m,d=e.m,e.d
    e.reset(domain(seed,nominal=True))
    q=d.qpos[3:7].copy()
    mj.mju_mulQuat(d.qpos[3:7],np.array([np.cos(heading*DEG/2),0.,0.,np.sin(heading*DEG/2)]),q)
    mj.mj_forward(m,d)
    mj.mj_step(m,d,nstep=1500)
    e.start=d.subtree_com[1].copy()
    e.up=d.xmat[1].reshape(3,3)[:,2].copy()
    initial=np.arctan2(d.xmat[1,3],d.xmat[1,0])
    c,s=np.cos(initial),np.sin(initial)
    local=np.array([[c,s],[-s,c]])
    ctrl=Walk(m,zero=who=='zero')
    obs=Estimate(m,d,seed,scale)
    w=obs.get(d)
    ctrl.reset(w)
    sat=0.;end='time';peak_yaw=0.;error=0.
    # Pose limits are relative to the true takeover heading. Joint limits stay unchanged.
    for k in range(500):
        cmd=ctrl.act(obs.get(d) if k else w)
        assert abs(cmd-d.ctrl).max()/DEG<=2.400001
        d.ctrl[:]=cmd
        for j in range(20):
            mj.mj_step(m,d);e.q[j]=d.qpos[7:];e.tau[j]=d.actuator_force
        sat+=np.sum((abs(e.tau)>e.cap-1.e-6).any(axis=1))
        rot=d.xmat[1].reshape(3,3)
        delta_yaw=np.arctan2(rot[1,0],rot[0,0])-initial
        delta_yaw=np.arctan2(np.sin(delta_yaw),np.cos(delta_yaw))
        peak_yaw=max(peak_yaw,abs(delta_yaw)/DEG)
        dx,dy=local@(d.subtree_com[1,:2]-e.start[:2])
        error=max(error,abs(dy))
        bad=(e.q<e.lo)|(e.q>e.hi)
        if bad.any():end='bound '+e.names[np.argwhere(bad)[0,1]]
        elif rot[:,2]@e.up<np.cos(.60) or abs(delta_yaw)>.75 or d.subtree_com[1,2]<.72*e.start[2]:end='pose'
        if end!='time':break
    assert not d.warning.number.any()
    return dict(policy=who,seed=seed,scale=scale,initial_yaw_deg=initial/DEG,stop=end,seconds=(k+1)*.02,
                dx_m=dx,dy_m=dy,max_dy_m=error,peak_heading_deg=peak_yaw,sat_pct=sat*5/(k+1))

if __name__=='__main__':
    jobs=[('ppo',85000,0.,a)for a in (90.,-120.,179.)]
    for scale in (1.,4.):
        jobs.extend((who,s,scale,0.) for s in range(85001,85007) for who in ('zero','ppo'))
    with mp.get_context('spawn').Pool(2)as pool:rows=pool.map(run,jobs,chunksize=1)
    save(D/'estimates.json',dict(hash=foot.digest(D/'weights.npz'),results=rows))
    for who in ('zero','ppo'):
        for scale in (0.,1.,4.):
            z=[t for t in rows if t['policy']==who and t['scale']==scale]
            if z:print(who,scale,sum(t['stop']=='time' for t in z),'/',len(z),np.mean([t['dx_m']for t in z]))
