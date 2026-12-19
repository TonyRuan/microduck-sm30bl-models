from identify import *
import copy
from functools import lru_cache
@lru_cache(None)
def initial(case,g,mu,lag,wait,pitch,roll,ratio):
 m=model(g,mu);d=setup(m,case,pitch,roll);buf=np.empty((20,8));u=d.ctrl.copy()
 for i in range(round(wait*50)):fast(m,d,u,buf,lag,LIMIT*ratio)
 return d
@lru_cache(None)
def data(file,rho,alpha):
 a=dict(np.load(file));a['gain']=gains(a,rho,alpha)
 return a
def predict(job):
 cfg,p=job
 case=p['case'];g=p.get('g',235);mu=p.get('mu',.75);lag=p.get('lag',0);cap=p.get('ratio',1.)
 m=model(g,mu)
 d=copy.copy(initial(case,g,mu,lag,p.get('wait',2.),p.get('pitch',0.),p.get('roll',0.),cap))
 current=cfg['case'];ref=data(cfg['file'],cfg['rho'],cfg['alpha']);T=len(ref['state'])
 pi=Track(m,ref,cfg['authority'],cfg['clip']);pi.reset(d);rows=np.empty((T+35,20,8));pen=0;worst=0
 for i in range(T+35):
  u=pi.act(d)
  fast(m,d,u,rows[i],lag,LIMIT*cap)
  if i<T:
   dev=np.linalg.norm(fwd(d.qpos[3:7])-ref['state'][min(i+1,T-1),1:4])
   pen+=dev
   if dev>.87:break
 err,z,v,w=metrics(m,d);good=bool(err<.065 and z>.19 and v<.043 and w<.34)
 a=rows[:i+1].reshape((-1,8))
 return dict(good=good,steps=i,err=err,score=80.*int(good)-4*pen-1.2*(T+34-i)-14*err-6*a[:,1].max()/RAD,over=a[:,1].max()/RAD,sat=a[:,2].sum())
def options(tag,case):
 for r in (.15,1.5,10.):
  for j in [.00045,.0025]:
   path=D/'logs'/(tag+case+str(j)+'.npz')
   for a in [.76,1.]:
    yield dict(file=str(path),case=case,rho=r,alpha=1.,authority=a,clip=.15)
def cond(case):
 yield dict(case=case)
 for k,vs in dict(pitch=[-1.3,1.5],roll=[-1.5,2.5],g=[231,239],wait=[1.9,2.1],mu=[.6,.85],ratio=[.96],lag=[2]).items():
  for v in vs:yield dict(case=case,**{k:v})
if __name__=='__main__':
 tag=sys.argv[1];cases=sys.argv[2:];labs=[]
 with Pool(4)as pool:
  for k in cases:
   sets=list(cond(k));candidates=list(options(tag,k))
   jobs=[(x,p)for x in candidates for p in sets];it=pool.imap(predict,jobs,chunksize=5)
   for x in candidates:
    rows=[next(it) for p in sets];x['file']=Path(x['file']).name
    l=dict(params=x,conditions=sets,results=rows,count=sum(r['good']for r in rows),score=sum(r['score']for r in rows))
    print(x['file'],x['rho'],x['authority'],l['count'],round(l['score'],1),''.join('Y'if v['good']else '-'for v in rows),flush=True)
    labs.append(l);save(D/'logs'/(tag+'_fit.json'),labs)
