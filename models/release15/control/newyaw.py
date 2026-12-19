from adjust import *
from sprint import run
import sprint as s
from collections import defaultdict
def job(a):
 i,ratio,lag,p,cnt,mu=a
 s.m.geom_friction[:,0]=mu
 z=run((i,ratio,lag,p,cnt))
 z['mu']=mu
 return z
def pool(vs,name,sc,n=900):
 jobs=[(i,r,k,p,n,mu)for i,p in enumerate(vs)for r,k,mu in sc]
 with mp.Pool(6,initializer=init,initargs=(os.getenv('MODEL',''),))as w:
  rows=[]
  for v in w.imap(job,jobs):
   rows.append(v)
   if len(rows)%len(sc)==0:print(v['id'],callback(rows[-len(sc):]),flush=True)
 save(name+'.json',rows)
def rollout():
 v=R.copy();vs=[]
 for k in [.08,.13,.17,.2,.24,.3]:
  for j in [-.5,-.35,-.2,-.05,.1,.25]:
   p=v.copy();p[21]=k;p[28]=j;vs.append(p)
 pool(vs,'syaw',[(1,0,.5),(1,0,.75)],1000)
if __name__=='__main__':rollout()
