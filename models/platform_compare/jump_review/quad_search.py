"""Feed-forward vertical jump probes for the short-leg quadruped. No base forces, no state writes after reset."""
from pathlib import Path
import argparse,json,numpy as np,mujoco as mj,sys
from concurrent.futures import ProcessPoolExecutor
D=Path(__file__).resolve().parent
A=D/'quad_jump';Q=D.parent/'quad'
V0=73*np.pi/30
cap=.980665
def load():
    global m,d,ctrl0,feet,qlo,qhi,equilibrium
    m=mj.MjModel.from_xml_path(str(Q/'scene.xml'));d=mj.MjData(m)
    feet=[m.site(k+'_sole').id for k in ['FL','FR','RL','RR']]
    qlo,qhi=m.jnt_range[1:].T
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id);ctrl0=d.ctrl.copy()
    mj.mj_step(m,d,nstep=400)
    equilibrium=mj.MjData(m);mj.mj_copyData(equilibrium,m,d)
# Bend, sagittal bias and mirrored stance width at compression, extension, catch & release timing
def commands(p,degps):
    bend,final,offset,angle,beta1,beta2,roll,withdraw,depth,pre,delay,fac=p
    slope=np.radians(degps)*.02
    sign=np.array([1.,1.,-1.,-1.]);side=np.array([1.,-1.,1.,-1.])
    def target(k,dx,spread,abd):
        return (ctrl0.reshape(4,3)+np.column_stack([abd*side, .5*(k-.94)+dx+spread*sign,np.full(4,.94-k)])).ravel()
    a=target(bend,offset,beta1,roll);b=target(final,angle,beta2,roll*.7)
    c=target(depth,withdraw,beta1*.2,roll*.6)
    n1=max(10,int(np.ceil(abs(a-ctrl0).max()/min(.032,slope))))
    n2=max(2,round(abs(bend-final)/slope*fac));n3=max(1,round(pre))
    out=[*np.linspace(ctrl0,a,n1+1)[1:],*([a]*5)]
    out.extend([b]*n2)
    out.extend([c]*n3)
    out.extend([ctrl0]*(round(delay)+20))
    out=np.clip(np.array(out),m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1])
    for i in range(1,len(out)):
        out[i]=out[i-1]+np.clip(out[i]-out[i-1],-slope,slope)
    return out,n1+5
def evaluate(item):
    p,degps=item
    U,on=commands(p,degps)
    mj.mj_copyData(d,m,equilibrium)
    best=-1.;max_tilt=0.;exc=0.;zmax=0.;vmax=0.;maxair=0;duration=0;air_best=0
    for i,u in enumerate(U):
        d.ctrl[:]=u
        if i<on-1 or i>on+34:
            mj.mj_step(m,d,nstep=20)
        else:
            for _ in range(4):
                mj.mj_step(m,d,nstep=5)
                z=d.site_xpos[feet,2].min()-.014
                best=max(best,z)
                if z>1e-6:
                    duration+=5
                    if duration>maxair:maxair=duration
                else:duration=0
                vmax=max(vmax,d.qvel[2])
                zmax=max(zmax,d.subtree_com[1,2])
        max_tilt=max(max_tilt,abs(d.qpos[5]))
        q=d.qpos[7:]
        exc=max(exc,(q-qhi).max(),(qlo-q).max())
        if exc>.05 or max_tilt>.24:break
    score=best*1000+maxair*.021+vmax*.04-280*exc-7*max_tilt-40*abs(d.qpos[5])-max(0,abs(d.qpos[0])-.02)*16
    return score,best*1000,maxair,float(np.degrees(2*max_tilt)),float(np.degrees(exc)),zmax,vmax
def main():
    cli=argparse.ArgumentParser();cli.add_argument('--rates',type=int,nargs='+',default=[120,240,360]);cli.add_argument('--n',type=int,default=92)
    cli.add_argument('--gen',type=int,default=8);cli.add_argument('--jobs',type=int,default=4);args=cli.parse_args()
    load()
    lo=np.array([.98,.255,-.16,-.19,-.10,-.10,-.10,-.19,.60,2,2,.65])
    hi=np.array([1.585,1.1,.15,.19,.10,.10,.1,.19,1.59,12,10,1.15])
    with ProcessPoolExecutor(args.jobs,initializer=load) as pool:
        for rate in args.rates:
            rng=np.random.default_rng(420+rate)
            mean=np.array([1.46,.68,0.,0.,0.,0.,0.,0.,1.30,5,5,.95])
            sigma=.16*(hi-lo)
            elite=np.tile(mean,(2,1));rows=[]
            for gen in range(args.gen):
                pop=rng.normal(mean,sigma,(args.n,len(mean))).clip(lo,hi)
                pop[:len(elite)]=elite
                if gen==0:
                    pop[:20]=np.array([[b,k,0,0,0,0,0,0,1.38,6,4,1] for b in [1.1,1.3,1.45,1.56] for k in [.35,.55,.75,.85,.95]])
                values=np.array(list(pool.map(evaluate,[(p,rate) for p in pop],chunksize=3)))
                order=np.argsort(values[:,0])[::-1]
                keep=pop[order[:max(5,args.n//6)]]
                mean=keep.mean(0);sigma=np.maximum(.79*keep.std(0)+.21*sigma,.006*(hi-lo))
                elite=keep[:2].copy()
                rows.append(dict(generation=gen,p=elite[0].tolist(),stats=values[order[0]].tolist()))
                print(rate,gen,values[order[0]].round(4),flush=True)
            (A/(str(rate)+'.json')).write_text(json.dumps(dict(count=args.gen*args.n,degps=rate,history=rows),indent=2))
            U,_=commands(elite[0],rate)
            np.savez_compressed(A/f'{rate}.npz',ctrl=np.vstack((np.tile(ctrl0,(20,1)),U,np.tile(ctrl0,(28,1)))))
if __name__=='__main__':main()
