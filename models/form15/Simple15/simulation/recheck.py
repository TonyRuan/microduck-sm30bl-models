"""Repeat the five free-base tests from the portable assets. No device or network I/O."""
from pathlib import Path
import json, numpy as np,mujoco as mj
from duck_env import Duck
D=Path(__file__).resolve().parent
def run(tag,ratio,lag,period=.320):
    e=Duck(tag,period_s=period);m,d=e.m,e.d
    m.actuator_forcerange[:]*=ratio
    e.reset(seed=0)
    hit=0;start=e.start.copy()
    for j in range(1000):
        prev=d.ctrl.copy()
        target=np.clip(e.ref.act(d)-e.bias,e.lo,e.hi)+e.bias
        cmd=prev+np.clip(np.clip(target,*m.actuator_ctrlrange.T)-prev,-np.radians(2.4),np.radians(2.4))
        bad=False
        for u in range(20):
            if u==lag:d.ctrl[:]=cmd
            mj.mj_step(m,d)
            hit+=int(max(np.max(abs(d.actuator_force[:5])),np.max(abs(d.actuator_force[10:])))>=.980665*ratio-1e-6)
            q=d.qpos[e.qa]
            bad|=bool(((q<e.envelope[:,0])|(q>e.envelope[:,1])).any())
        if bad:break
    t=(j+1)*.02
    return t,100*hit/((j+1)*20),d.subtree_com[1,0]-start[0]
if __name__=='__main__':
    a=json.loads((D.parent/'evidence/validation.json').read_text())
    for t in a:
        if t['label']not in ('reference','simple'):continue
        s,r,l=t['label'],t['ratio'],t['lag_ms']
        seconds,sat,dx=run(s,r,l)
        print(s,r,l,round(seconds,2),round(sat,3),round(dx,4),flush=True)
        assert abs(seconds-t['seconds'])<1e-5 and abs(sat-t['any_leg_hit_pct'])<.001 and abs(dx-t['dx_m'])<.002

    for t in json.loads((D.parent/'evidence/simple_period.json').read_text()):
        if t['profile']!='t336':continue
        r,l=t['ratio'],t['lag']
        seconds,sat,dx=run('simple',r,l,.336)
        print('simple 336ms',r,l,round(seconds,2),round(sat,3),round(dx,4),flush=True)
        assert abs(seconds-t['seconds'])<1e-5 and abs(sat-t['sat'])<.001 and abs(dx-t['dx'])<.002
