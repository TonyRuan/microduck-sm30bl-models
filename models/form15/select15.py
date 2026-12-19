from rollout15 import *
from match import quick,grid,score,select
def stress(a):
    name,pr,ratio,lag=a
    walk_test.PARAMS=D/'controls'/(pr+'.json')
    e=walk_test.Trial(D/'scene'/(name+'.xml'),ratio,lag);log=[e.measure()]
    for j in range(1000):
        why,detail=e.step();log.append(e.measure())
        if why:break
    states,cmd,com,sole,clear,load,slip,yaw,tilt,torso=map(np.asarray,zip(*log));t=np.arange(len(log))*.02
    ev=[a for a in walk_test.swing_events(t,sole,clear,load) if a['foot_swing_dx_mm']>1]
    hist=np.concatenate([f[0]for f in e.trace]);tau=hist[:,np.r_[0:5,10:15]]
    rms=np.sqrt(np.mean(tau**2,axis=0))
    return dict(lab=name,profile=pr,ratio=ratio,lag=lag,seconds=t[-1],why=why,detail=detail,dx=com[-1,0]-com[0,0],dy=com[-1,1]-com[0,1],yaw=np.degrees(yaw[-1]),lift=np.median([p['fully_clear_mm'] for p in ev]) if ev else 0,steps=len(ev),switch=sum(a['side']!=b['side'] for a,b in zip(ev,ev[1:])),slip=slip[load>3].mean()*1e3,sat=np.mean(np.max(abs(tau),axis=1)>.980665*ratio-1e-6)*100,rms=max(rms),sum2=sum(rms**2),neck=np.sqrt(np.mean(hist[:,5]**2)))
def choose(cases,name):
    with mp.Pool(6)as p:
        a=[]
        for v in p.imap(stress,[(k,pr,r,l)for r,l in ((1,0),(.85,0),(1,5))for k,pr in cases],chunksize=1):
            print(v['lab'],v['profile'],v['ratio'],v['lag'],v['seconds'],v['detail'],*[round(v[i],3)for i in ('dx','dy','sat','slip','rms','neck')],flush=True)
            a.append(v)
        save(D/'data'/name,a)
if __name__=='__main__':
    if sys.argv[1]=='first':
        for name,d,b,t,n in [('flat',0,6,0,0),('flat6',0,6,6,0),('safe',0,0,8,-2),('soft',0,0,8,0)]:
            build(name,d,0,b,t,n)
        cases=[('stock','r100_0'),('plain','r100_0'),('plain','r78_-35'),('plain','r84_-35'),('flat','r100_0'),('flat6','r100_0'),('safe','r100_0'),('soft','r100_0'),('safe','r84_-35'),('e','r100_-35'),('bend','r109_35'),('bend','r104_35'),('slim','r90_35')]
    else:cases=[tuple(a.split(','))for a in sys.argv[2:]]
    choose(cases,sys.argv[1]+'.json')
