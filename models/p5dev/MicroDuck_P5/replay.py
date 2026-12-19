"""Verify every archived nominal episode by playing position targets back into the unmodified XML."""
from core import *
def prefix(m,j):
 d=neutral(m);w=Walk(m,read(D/'simulation/balance.gait.json'));seq=[];u0=m.key_ctrl[0].copy()
 for i in range(round(j['at']*50)):
  if i<80:
   s=min((i+1)/50,1.);u=u0+(w.goal-u0)*s*s*(3-2*s)
  else:
   if i==80:w.reset(d)
   u=w.act(d)
  d.ctrl[:]=u
  for _ in range(20):
   limit(m,d);mj.mj_step(m,d);seq.append(d.qpos.copy())
 d.qvel[:2]+=j['dv']
 return d,np.array(seq)
def replay(p):
 j=read(p.with_suffix('.json'));name=j['case'];m=load('balance',j.get('g',235));m.geom_friction[m.geom_contype>0,0]=j.get('mu',.75)
 d=prefix(m,j)[0] if name.startswith('push')else setup(m,name,j.get('pitch',0.),j.get('roll',0.),j.get('drop',.002))
 with np.load(p,allow_pickle=False)as z:q=z['qpos'];ctrl=z['ctrl'];initial=z['q0']
 assert np.allclose(d.qpos,initial,atol=1e-14,rtol=0)
 import fast
 t=0;er=0;buf=np.zeros((20,8))
 for u in ctrl:
  fast.fast(m,d,u,buf,j.get('lag',0),LIMIT*j.get('ratio',1));t+=20
  er=max(er,float(np.max(np.abs(d.qpos-q[t-1]))))
 return dict(name=str(p.relative_to(D)),steps=t,max_qpos_error_at_command_ticks=er)
if __name__=='__main__':
 from multiprocessing import Pool
 files=sorted([*(D/'verified').glob('*.npz'),*(D/'retry').glob('*.npz')])
 with Pool(3)as pool:results=pool.map(replay,files)
 for a in results:print(a,flush=True)
 save(D/'verified/replay.json',results);assert max(a['max_qpos_error_at_command_ticks'] for a in results)<1.e-8
