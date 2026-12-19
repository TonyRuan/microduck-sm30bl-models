"""Ablation for 11 failed plans with high neck load. Off by default. No reset or torque disable."""
from holdout import *
class Relax:
 def __init__(self):self.n=0;self.on=False;self.switch=None
 def act(self,m,d,u,t):
  # Move neck/head targets slowly toward their own observed angles only once down and quiet.
  if d.qpos[2]<.15 and np.linalg.norm(d.qvel[:3])<.06 and np.linalg.norm(d.qvel[3:6])<.45:self.n+=1
  else:self.n=0
  if self.n>=10 and not self.on:
   self.on=True;self.base=d.ctrl.copy();self.switch=t
  if not self.on:return u
  lo,hi=m.actuator_ctrlrange.T
  goal=d.qpos[7:];v=self.base.copy()
  v[5:9]+=np.clip(goal[5:9]-v[5:9],-1.5*RAD,1.5*RAD)
  self.base=np.clip(v,lo,hi)
  return self.base.copy()
def test(j):
 old=j.pop('_old')
 x=run(j)
 print(x['tag'],x.get('rest_tick'),x['getup'],old['rise']['neck_ms'],x['rise']['neck_ms'],round(old['rise']['peak5_head']),round(x['rise']['peak5_head']),round(old['rise']['max_deg'],2),round(x['rise']['max_deg'],2),flush=True)
 return x
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=D/'replay');a=p.parse_args();a.out.mkdir(exist_ok=True,parents=True)
 group=[]
 for f in ('refine','unseen'):
  for y in read(D/'verified'/(f+'.json')):
   if not y['getup']and y['planner']:
    j={k:v for k,v in y.items()if k in ('case','tag','brace','after','plan','pitch','roll','g','mu','ratio','wait','lag')}
    j.update(_old=y,relax=True)
    group.append(j)
 with Pool(7)as pool:
  vals=[]
  for item in pool.imap_unordered(test,group):
   vals.append(item);save(a.out/'relax.json',sorted(vals,key=lambda x:x['tag']))
