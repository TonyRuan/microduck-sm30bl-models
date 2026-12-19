"""Search bounded periodic servo trajectories, scored from actual floating-base rollouts."""
import argparse
import ctypes as c
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import os
import threading

import cma
import numpy as np

HERE=Path(__file__).resolve().parent
DEF_SCENE=HERE.parent/'model/scene.xml'
def load_accelerator():
    override=os.environ.get('DUCK_OSCILLATOR')
    if override:
        return c.CDLL(override)
    from build_optimizer import build,target_file
    local=target_file()
    if not local.exists():
        local=build()
    return c.CDLL(str(local))

api=load_accelerator()
mat=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
api.create_sim.argtypes=[c.c_char_p];api.create_sim.restype=c.c_void_p
api.rollout.argtypes=[c.c_void_p,mat,c.c_int,mat,c.c_double,c.c_double];api.rollout.restype=c.c_int
state=threading.local()
scene=DEF_SCENE
api.set_domain.argtypes=[c.c_void_p,c.c_double,c.c_double,c.c_int]
def run(p,seconds=4.,dv=(0,0),*,torque=1.,friction=-1.,speed_curve=False):
    if not hasattr(state,'sim'):
        state.sim=api.create_sim(str(scene).encode())
        if not state.sim:raise RuntimeError(scene)
    api.set_domain(state.sim,torque,friction,int(speed_curve))
    n=round(seconds/.02);matrices=np.zeros((n,68))
    end=api.rollout(state.sim,np.ascontiguousarray(p,dtype=float),n,matrices,*dv)
    return matrices[:end]

def measures(x,period):
    start=min(32,len(x)//3)
    p=x[start:]; n=len(p); ts=np.arange(n)*.02
    values=[];episodes=[]
    for ix in (0,1):
        cols=[6+3*ix,8+3*ix,12+ix]
        pos,z,load=p[:,cols].T
        free=(z>.0018)&(load<.6)
        changes=np.diff(np.r_[False,free,False].astype(int))
        ev=[]
        for a,b in zip(np.flatnonzero(changes==1),np.flatnonzero(changes==-1)):
            if b-a>=2 and b<len(p):
                step=pos[min(b+1,n-1)]-pos[max(a-1,0)]
                ev.append((round(float(ts[a]),3),round(float(z[a:b].max()),5),round(float(step),5)))
        episodes.append(ev)
        count=round(n*.02/period);samples=np.array_split(np.arange(n),max(1,count))
        peaks=np.array([z[i].max() for i in samples])
        # reward usable clearance in each swing cycle, completed positive-advance steps both sides
        lift=np.mean(np.clip(peaks/.006,0,1.3))
        useful=sum(np.clip(d/.012,-.3,1.5)*np.clip(h/.004,0,1.2) for _,h,d in ev)
        values.append((lift,useful/max(count,1)))
    dx=float(x[-1,0]-x[0,0])
    dy=float(x[-1,1]-x[0,1])
    tilt=float(np.sqrt((p[:,3:5]**2).sum(1)).mean())
    slips=float(p[:,18:20].sum(1).mean())
    # positive transfer with correctly loaded opposite sole
    unilateral=(p[:,12:14]<.8) & (np.flip(p[:,12:14],axis=1)>15.)
    duty=np.mean(unilateral,axis=0)
    stride=np.mean(np.maximum(0,duty-.36))
    return dict(dx=dx,dy=dy,t=len(x)*.02,tilt=tilt,slip=slips,duty=duty.tolist(),score_lift=[v[0] for v in values],score_steps=[v[1] for v in values],episodes=episodes,yaw=float(p[-1,5]),h=float(p[-1,2]),mean_roll=float(p[:,3].mean()))

def score(p,seconds=4.,low_slip=False):
    x=run(p,seconds);r=measures(x,np.clip(p[0],.32,1.3))
    if low_slip:
        if len(x)<seconds*50-.1:
            return 5.*len(x)/(seconds*50)
        tilt=r['tilt']
        lateral=np.max(np.abs(x[:,1]-x[0,1]))
        heading=np.max(np.abs(x[:,5]))
        effort=np.mean(np.maximum(0,np.abs(x[:,50:65])/.980665-.78))/.22
        return (30+2*min(r['dx']/seconds/.09,1.)+min(r['score_lift'])+min(r['score_steps'])
                +1.5*min(min(r['duty']),.19)/.19-1.6*r['slip']/.02-.5*tilt/.07
                -.65*lateral/.035-.35*heading/.13-1.2*effort)
    duration=r['t']/seconds
    lifts=np.array(r['score_lift']);steps=np.array(r['score_steps']);duty=np.array(r['duty'])
    vel=r['dx']/max(r['t'],1)
    quality=2.*(lifts.min()+.3*lifts.mean())+1.3*(steps.min()+steps.mean()*.25)+1.3*np.minimum(duty,.18).min()/.18+3.*np.clip(vel/.07,-1,1)-1.3*abs(r['dy'])/.10-1.2*abs(r['yaw'])-1.8*r['tilt']-1*r['slip']/.15
    return (12+quality)*duration + min(r['t'],.5)*.2
# phase-locked lift of both kinematic knee/hip units, free amplitudes fitted by simulation
INITIAL=np.array([.66,.6, 0,0, -.10,-.015, -2, 0, 3,3, 5, 0, 6,6,6, 0,2,-2, -.7,-.05, 0,0,0,0, 0.,0.])
SPREAD=np.array([.16,.25, 6,6,.8,.035, 3.5, 6,8,8,5, 5,8,8,6, 4,5,5,.6,.035, 3,.4,2,2,.7,12.])

def domain_score(p,seconds):
    """Rank the worst of three motor capacities and a separate slippery-floor case."""
    values=[]
    for ratio,mu in ((.90,-1.),(.95,-1.),(1.,-1.),(1.,.50)):
        sample=run(p,seconds,torque=ratio,friction=mu,speed_curve=True)
        r=measures(sample,np.clip(p[0],.32,1.3))
        survive=r['t']/seconds
        lateral=np.max(np.abs(sample[:,1]-sample[0,1]))
        yaw=np.max(np.abs(sample[:,5]))
        velocity=r['dx']/r['t']
        quality=(2*np.clip(velocity/.07,-1,1.1)+min(r['score_lift'])+.8*min(r['score_steps'])
                 +.9*min(min(r['duty']),.18)/.18-.28*lateral/.035-.3*yaw/.2-.4*r['slip']/.025)
        values.append(survive*(14+quality))
    return .55*np.min(values[:3])+.27*np.mean(values[:3])+.18*values[3]

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=4.)
    parser.add_argument('--seed',type=int,default=8)
    parser.add_argument('--pop',type=int,default=26)
    parser.add_argument('--gens',type=int,default=60)
    parser.add_argument('--workers',type=int,default=6)
    parser.add_argument('--start',type=Path)
    parser.add_argument('--multi-domain',action='store_true',help='Score 90%, 95%, 100% motor authority and a separate low-friction floor with speed-sensitive torque.')
    parser.add_argument('--low-slip',action='store_true',help='Refine a viable gait for loaded-foot slip, heading and effort.')
    parser.add_argument('--sigma',type=float,default=.62)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--scene',type=Path,default=DEF_SCENE)
    args=parser.parse_args(); global scene;scene=args.scene.resolve()
    center=INITIAL if args.start is None else np.array(json.loads(args.start.read_text())['parameters'])
    search=cma.CMAEvolutionStrategy(np.zeros(len(center)),args.sigma,{'popsize':args.pop,'seed':args.seed,'verbose':-9,'CMA_diagonal':10})
    args.out.parent.mkdir(parents=True,exist_ok=True)
    rank=(lambda p: domain_score(p,args.seconds)) if args.multi_domain else (lambda p: score(p,args.seconds,args.low_slip))
    best=-1e6
    with ThreadPoolExecutor(args.workers) as pool:
        for gen in range(args.gens):
            pop=search.ask()
            if gen==0:pop[-1]=np.zeros(len(center))
            param=[center+SPREAD*v for v in pop]
            qual=list(pool.map(rank,param));search.tell(pop,[-a for a in qual])
            j=int(np.argmax(qual))
            if qual[j]>best+.001:
                best=qual[j]; pp=param[j]
                r=measures(run(pp,args.seconds),np.clip(pp[0],.32,1.30))
                out=dict(generation=gen,score=best,parameters=pp.tolist(),metrics=r)
                args.out.write_text(json.dumps(out,indent=2))
                print(gen,round(best,3),[round(r[k],4) for k in ('t','dx','dy','tilt','slip')], [len(es) for es in r['episodes']],np.round(r['duty'],2),flush=True)
if __name__=='__main__':main()
