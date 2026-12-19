"""Search a second family of pulses with interpolated targets and a conservative speed-dependent drive cap."""
import numpy as np, mujoco as mj,json
from concurrent.futures import ProcessPoolExecutor
import quad_search as qs
from quad_search import A,V0,cap,commands
def measure(job):
    p,rate=job
    m,d=qs.m,qs.d
    U,on=commands(p,rate);mj.mj_copyData(d,m,qs.equilibrium)
    m.actuator_forcerange[:]=[-cap,cap]
    best=-1.;vel=0.;peak=.0;top=.0;duration=0;longest=0;exc=0.;tilt=0.;wmax=0.;above=0.;prev=qs.ctrl0
    for i,u in enumerate(U):
        if i<on-2 or i>on+28:
            m.actuator_forcerange[:]=[-cap,cap]
            d.ctrl[:]=u;mj.mj_step(m,d,nstep=20)
        else:
            for n in range(1,6):
                w=d.qvel[6:];v=np.clip((1-abs(w)/V0)*3*cap,0,cap)
                m.actuator_forcerange[:,0]=np.where(w<0,-v,-cap);m.actuator_forcerange[:,1]=np.where(w>0,v,cap)
                d.ctrl[:]=prev+(u-prev)*(.2*n-.075);mj.mj_step(m,d,nstep=4)
                z=(d.site_xpos[qs.feet,2].min()-.014)*1e3
                if z>0:
                    duration+=4;longest=max(longest,duration)
                    mj.mj_subtreeVel(m,d)
                    vel=max(vel,d.subtree_linvel[1,2])
                    top=max(top,d.subtree_com[1,2])
                else:duration=0
                best=max(best,z);wmax=max(wmax,abs(d.qvel[6:]).max())
                peak=max(peak,d.subtree_com[1,2])
        prev=u
        q=d.qpos[7:]
        exc=max(exc,(q-qs.qhi).max(),(qs.qlo-q).max())
        tilt=max(tilt,abs(d.qpos[5]))
        if exc>.03 or tilt>.15:break
    score=(best*.63+longest*.023+vel*9+np.clip((top-.15775)*400,-.95,.8)
           -350*exc-10*tilt-25*abs(d.qpos[5])-max(0,abs(d.qpos[0])-.01)*45-1.7*max(0,wmax-V0))
    return score,best,longest,vel,top,wmax,tilt,exc
if __name__=='__main__':
    qs.load();N=96
    lo=np.array([.96,.275,-.15,-.16,-.12,-.12,-.08,-.14,.8,1,2,.75])
    hi=np.array([1.59,1.2,.12,.16,.12,.12,.08,.14,1.55,10,10,1.12])
    with ProcessPoolExecutor(4,initializer=qs.load) as pool:
        for rate in (240,360,120):
            ref=json.loads((A/f'{rate}.json').read_text())['history'][-1]['p']
            means=np.array(ref);sig=.09*(hi-lo)
            elite=np.array([ref])
            rng=np.random.default_rng(rate+45);rows=[]
            for gen in range(10):
                pop=np.clip(rng.normal(means,sig,(N,len(means))),lo,hi)
                pop[:len(elite)]=elite
                if gen<4:
                    pop[-18:]=np.clip(rng.normal([1.4,.75,0,0,0,0,0,0,1.39,6,4,.98],.12*(hi-lo),(18,len(means))),lo,hi)
                v=np.array(list(pool.map(measure,[(p,rate) for p in pop],chunksize=3)))
                order=np.argsort(-v[:,0]);keep=pop[order[:14]];elite=keep[:4].copy()
                means=keep.mean(0);sig=np.maximum(.73*keep.std(0)+.27*sig,.007*(hi-lo))
                print(rate,gen,v[order[0]].round(4),flush=True)
                rows.append(dict(generation=gen,p=elite[0].tolist(),stats=v[order[0]].tolist()))
            (A/f'interp{rate}.json').write_text(json.dumps(rows,indent=2))
            U,_=commands(elite[0],rate)
            np.savez_compressed(A/f'interp{rate}.npz',ctrl=np.vstack((np.tile(qs.ctrl0,(20,1)),U,np.tile(qs.ctrl0,(28,1)))))
