"""A held-out test for early intervention, independently scored from ground recovery."""
from train import run,init,Pool
from core import *
if __name__=='__main__':
 w=read(D/'policies/reflex.json')['reflex']['params']
 b=read(D/'policies/brace.json')
 jobs=[]
 for k in ['+','-','ff','fb','fl','fr']:
  for seed in range(34001,34017):
   jobs.extend([(k,None,seed),(k,w if k in ('+','-')else b[k]['params'],seed)])
 with Pool(3,initializer=init)as pool:r=np.array(pool.map(run,jobs,chunksize=3)).reshape(6,16,2,8)
 rows={}
 for i,name in enumerate(['+','-','ff','fb','fl','fr']):
  print(name,r[i,:,:,1].sum(0),np.round(r[i,:,:,2:5].mean(0),2),flush=True)
  rows[name]=r[i]
 save(D/'verified/field.json',dict(seeds='34001..34016',order=['fixed','trained'],fields=['cost','catch_or_brace_angle_flag','ground5','head5','over_deg','sat_ms','neck_ms','speed'],results=rows))
