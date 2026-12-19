from base import *
import multiprocessing as mp,itertools,tempfile
import walk_test as w
def quick(a):
    lab,profile,seconds=a
    w.PARAMS=D/'controls'/(profile+'.json')
    e=w.Trial(D/'scene'/(lab+'.xml'),1,0)
    log=[e.measure()]
    for j in range(round(seconds/.02)):
        why,detail=e.step();log.append(e.measure())
        if why:break
    states,cmd,com,sole,clear,load,slip,yaw,tilt,torso=map(np.asarray,zip(*log));t=np.arange(len(log))*.02
    ev=[a for a in w.swing_events(t,sole,clear,load) if a['foot_swing_dx_mm']>1]
    hist=np.concatenate([f[0]for f in e.trace]);tau=hist[:,np.r_[0:5,10:15]]
    rms=np.sqrt(np.mean(tau**2,axis=0))
    return dict(lab=lab,profile=profile,seconds=t[-1],why=why,detail=detail,dx=com[-1,0]-com[0,0],dy=com[-1,1]-com[0,1],yaw=np.degrees(yaw[-1]),lift=np.median([p['fully_clear_mm'] for p in ev]) if ev else 0,steps=len(ev),switch=sum(a['side']!=b['side'] for a,b in zip(ev,ev[1:])),slip=slip[load>3].mean()*1e3,sat=np.mean(np.max(abs(tau),axis=1)>.980664)*100,rms=max(rms),sum2=sum(rms**2),neck=np.sqrt(np.mean(hist[:,5]**2)))
def select(a):
    return a['why']is None and a['steps']>a['seconds']*5.1 and a['lift']>=5 and a['switch']>=a['steps']-3 and abs(a['dy'])<.1 and a['dx']>.070*a['seconds']
def score(a):return 0.02*a['sat']+.2*a['sum2']+.8*a['rms']+.55*a['neck']+.015*a['slip']+.55*abs(a['dy'])
def grid():
    for amp,bias in itertools.product([.78,.84,.9,.95,1,1.04,1.09],[0,-.35,.35]):
        p=read(F/'portable/full_control.json')
        par=p['parameters'];par[2]*=amp;par[3]*=amp;par[6]+=bias
        p.update(search='lateral match',amplitude_scale=amp,roll_bias_change=bias)
        name='r%d_%d'%(round(amp*100),round(bias*100));save(D/'controls'/(name+'.json'),p)
        yield name
if __name__=='__main__':
    labs=sys.argv[1:]
    prof=list(grid())
    with mp.Pool(6)as pool:
        a=pool.map(quick,[(k,r,10)for k in labs for r in prof],chunksize=1)
    save(D/'data/match.json',a)
    for k in labs:
        good=sorted([r for r in a if r['lab']==k and select(r)],key=score)
        print(k,len(good))
        for t in good[:4]:print(t['profile'],*[round(t[i],3) for i in ['dx','dy','sat','rms','sum2','neck','slip','lift']])
