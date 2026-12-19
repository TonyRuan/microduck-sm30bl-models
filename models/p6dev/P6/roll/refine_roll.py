"""P6 rolling, local direct policy search around a previously saved action waveform.
Uses the same motor limits as verify_roll, does not alter the saved waveform.
"""
from verify_roll import ROOT,setup,load,mj,RAD,save,fwd
from fast import fast
from multiprocessing import Pool
import argparse,copy
import numpy as np

def init(params):
    global m,d,base,lag,cap
    m=load('balance',params.mass)
    m.geom_friction[m.geom_contype>0,0]=params.mu
    lag=params.delay
    cap=.980665*params.ratio
    d=setup(m,'back',params.pitch)
    scratch=np.empty((20,8))
    for i in range(100):
        fast(m,d,m.key_ctrl[0],scratch,lag,cap)
    base=np.load(ROOT/'back_roll.npy')

def evaluate(x):
    h=copy.copy(d)
    T=np.empty((len(x),20,8))
    for i,u in enumerate(x):
        fast(m,h,u,T[i],lag,cap)
    z=fwd(h.qpos[3:7])
    error=np.linalg.norm(z-[-.938,0,.347])
    speed=np.linalg.norm(h.qvel)
    over=T[:,:,1].max()/RAD
    v=T[:,:,6].max()
    peak=np.max(np.convolve(T[:,:,5].ravel(),np.ones(5)/5,'valid'))
    ready=z[0]<-.90 and abs(z[1])<.045 and abs(z[2]-.35)<.045 and speed<.12
    score=error*100 + max(v-7.63,0)*30 + over*300 + peak*.016 + max(0,speed-.06)*12
    return dict(score=score,ready=bool(ready),up=z,over_deg=over,mechanical_speed=v,peak5_head=peak,qvel_norm=speed)

def samples(n,seed):
    yield base.copy()
    rng=np.random.default_rng(seed)
    w=np.interp(np.arange(len(base)),[0,10,21,32],[0,1,.6,0])
    axes=[1,2,3,5,6,12,13,14]
    for j in range(n):
        x=base.copy()
        delta=rng.normal(size=8)*np.array([.15,1,1,.3,.8,.7,.6,.2])*[.12,.4,1.,2.][(j//2)%4]
        x[:,axes]+=w[:,None]*delta*RAD
        yield np.vstack((np.tile(m.key_ctrl[0],((j+1)//8,1)),x))

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--mass',type=int,default=235)
    ap.add_argument('--mu',type=float,default=.75)
    ap.add_argument('--ratio',type=float,default=1.)
    ap.add_argument('--delay',type=int,choices=range(20),default=0)
    ap.add_argument('--pitch',type=float,default=0.)
    ap.add_argument('--seed',type=int,default=1389)
    ap.add_argument('--samples',type=int,default=60)
    ap.add_argument('--jobs',type=int,default=2)
    args=ap.parse_args()
    if not 0<args.ratio<=1:ap.error('ratio must lie in (0,1]')
    init(args)
    X=list(samples(args.samples,args.seed))
    with Pool(args.jobs,initializer=init,initargs=(args,))as pool:
        Y=pool.map(evaluate,X,chunksize=1)
    feasible=[i for i,a in enumerate(Y)if a['ready'] and a['over_deg']==0 and a['mechanical_speed']<7.6445]
    k=min(feasible,key=lambda i:Y[i]['score']) if feasible else None
    save(ROOT/'roll_search.json',dict(params=vars(args),results=Y,candidate=k))
    if k is not None:
        np.save(ROOT/'roll_proposal.npy',X[k])
        print('Candidate only. Check 1 ms CAD, stop reactions, and downstream handoff before use.',k,Y[k])
    else:
        print('No candidate passed.')
