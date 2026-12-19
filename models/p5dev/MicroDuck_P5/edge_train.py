"""Search a gentle preparatory roll for the observed edge-on landing. Experimental only."""
from holdout import *
from fast import fast
import copy
from edge import Controller,wave
def init():
 global case,m,d,k,cap,buf
 case=next(x for x in cases() if x['tag']=='left1_unseen')
 m=model(case['g'],case['mu']);d=setup(m,'left',case['pitch'],case['roll']);buf=np.empty((20,8))
 k=case['lag'];cap=LIMIT*case['ratio']
 for _ in range(round(50*case['wait'])):fast(m,d,m.key_ctrl[0],buf,k,cap)
def trial(x):
 h=copy.copy(d);p=wave(m,d.ctrl,x);mx=0.;hit=0.;se=0
 for u in p:
  fast(m,h,u,buf,k,cap);hit=max(hit,buf[:,5].max());mx=max(mx,buf[:,1].max()/RAD)
 for j in range(45):
  fast(m,h,d.ctrl,buf,k,cap);hit=max(hit,buf[:,5].max());mx=max(mx,buf[:,1].max()/RAD)
  if j>=27:
   fr=fwd(h.qpos[3:7])
   se+=min(np.linalg.norm(fr-[.719,-.629,-.295]),np.linalg.norm(fr-[.984,0.,-.179]))
 success=Controller(m)._ready(h)
 return dict(x,up=fwd(h.qpos[3:7]),ready=success,score=se+hit*.005+12*mx+2*(not success),head=hit,over=mx)
def jobs():
 r=np.random.default_rng(319)
 for j in range(144):
  a=int(r.integers(9,22));q=r.normal(size=15)*[5,6,18,14,15,14,16,5,4,0,5,6,18,14,15];q=np.clip(q,-a*4.,a*4.)
  yield dict(delta_deg=q,timing=[a,int(r.integers(3,14)),a])
if __name__=='__main__':
 with Pool(3,initializer=init)as pool:
  rows=[]
  for y in pool.imap_unordered(trial,jobs()):
   rows.append(y)
   if y['ready']:print(len(rows),round(y['score'],3),round(y['over'],3),round(y['head'],2),flush=True)
   if len(rows)%12==0:save(D/'logs/edge.json',sorted(rows,key=lambda a:a['score']))
