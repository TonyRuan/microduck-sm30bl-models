"""Optimize the 50 Hz gait with 1 kHz motor penalties. All 15 motors and original joint limits retained."""
from native import *
import time, argparse,cma
spring=D.parent/'assist/ks_0.200_ref_1.20.xml'
def assess(x,dur,ratio=1):
    dx,dy,_=x[-1,:3]-x[0,:3]
    qmin=x[:,98:113].min(0)-limits[:,0]
    qmax=limits[:,1]-x[:,113:128].max(0)
    margin=np.minimum(qmin,qmax)
    margin[9]+=.48
    ex=np.maximum(.36-margin,0)
    tau=np.sqrt(x[:,68:83].mean(0))
    sat=x[:,83:98].mean(0)
    vel=dx/dur
    slip=x[:,18:20].sum(1).mean()
    d_y=np.max(abs(x[:,1]-x[0,1]))
    yaw=np.max(abs(x[:,5]))
    tilt=np.abs(x[:,3:5]).mean()
    fast=x[min(65,len(x)//3):]
    k=0
    n=max(len(fast)/16,1)
    heights=[];sw=[];prog=[]
    for i in (0,1):
        pos=fast[:,6+3*i]
        z=fast[:,8+3*i]
        off=(fast[:,12+i]<1)&(fast[:,13-i]>3)
        edge=np.diff(np.r_[False,off,False].astype(int))
        a=np.where(edge==1)[0];b=np.where(edge==-1)[0]
        ix=(b-a>=2)&(b<len(pos));a=a[ix];b=b[ix]
        h=np.array([max(z[u:v]) for u,v in zip(a,b)])
        s=pos[b]-pos[a]
        sw.append(np.sum((h>.002)&(s>.003))/n)
        heights.append(np.clip(h/.009,0,1).sum()/n)
        prog.append(np.clip(s/.018,0,1).sum()/n)
    cost=45*(1-len(x)/(50*dur))+3*ex.sum()+2*min(max(0,-margin.min()),3)
    cost+=1.4*abs(vel-.072)/.015 + .7*max(0,.067-vel)/.006
    cost+=.7*d_y/.035+.8*yaw/.16+tilt*5+.7*slip/.012
    cost+=2.0*(1-min(sw))+1.5*(1-min(heights))+1.3*(1-min(prog))
    cost+=9*sat.max()+6*sat.sum()+12*x[:,129].mean()+2.9*sum(tau**2)+4*tau.max()
    return dict(cost=float(cost),x=round(float(dx),4),y=round(float(dy),4),yaw=round(float(yaw),4),slip=round(float(slip),4),
     sat=(sat*100).round(2).tolist(),rms=tau.round(3).tolist(),margin=margin.round(2).tolist(),step=np.round(sw,2).tolist(),lift=np.round(heights,2).tolist())
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',default='a');ap.add_argument('--seed',type=int,default=53);ap.add_argument('--gens',type=int,default=32)
    ap.add_argument('--pop',type=int,default=18);ap.add_argument('--s',type=float,default=.55);ap.add_argument('--dur',type=float,default=3.52)
    ap.add_argument('--start',default=None);ap.add_argument('--spring',action='store_true')
    ap.add_argument('--ratio',type=float,default=1.);ap.add_argument('--both',action='store_true')
    ap.add_argument('--flex',type=int,default=0)
    ap.add_argument('--workers',type=int,default=8)
    a=ap.parse_args()
    out=D/(a.out+'.json');t=time.monotonic()
    init=orig.copy() if a.start is None else np.array(read(D/(a.start+'.json'))['parameters'])
    scale=np.array([.012,.14,.96,.55,.16,.007,.84,1.1,1.1,1,1.8,1.1,1.2,1.,1.6,.88,.8,.90,.18,.01,.52,.11,.47,.5,.28,4])
    sg=cma.CMAEvolutionStrategy(np.zeros(len(init)),a.s,dict(popsize=a.pop,seed=a.seed,verbose=-9,CMA_diagonal=8))
    scene=spring if a.spring else SCENE
    if a.flex:
        scene=D/f'stand{a.flex}.xml'
        limits[:]=np.array(list(read(scene.with_suffix('.json')).values()))
    def score(p):
        x=sim(p,a.dur,a.ratio,scene=scene);v=assess(x,a.dur,a.ratio)
        if a.both:
            w=assess(sim(p,a.dur,.9,scene=scene),a.dur,.9)
            v['cost']=.5*v['cost']+.5*w['cost']
            v['derated']=w
        return v
    records=[];best=1e6
    with ThreadPoolExecutor(a.workers) as pool:
        for it in range(a.gens):
            study=sg.ask()
            if it==0:study[0]=np.zeros(len(init))
            ps=np.array([init+scale*u for u in study])
            ps[:,0]=np.clip(ps[:,0],.32,.42)
            logs=list(pool.map(score,ps));scores=[r['cost'] for r in logs];sg.tell(study,scores)
            for i in np.argsort(scores)[:4]:
                records.append(dict(step=it,parameters=ps[i].tolist(),metrics=logs[i]))
            win=records[-4];v=win['metrics']
            if v['cost']<best or it%5==0:
                print(it,round(time.monotonic()-t,1),round(v['cost'],3),v['x'],v['y'],v['yaw'],v['slip'],np.round(v['sat'],1),min(v['margin']),v['step'],v['lift'],flush=True)
            if v['cost']<best:
                best=v['cost'];out.write_text(json.dumps(win,indent=2))
            (D/(a.out+'_hist.json')).write_text(json.dumps(records))
if __name__=='__main__':main()
