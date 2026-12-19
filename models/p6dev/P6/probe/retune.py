from seat import *
import contact,copy
from controller import commands,routes
m=contact.m=apparatus({})
basis=[55.025,54.025,355.,355.,.43]
def step(d,u):return contact.step(d,u,basis)
def replan(k):
 l=routes[k]['turn_start'];r=routes[k]['rise_start'];U=commands[k]
 d=setup(m,k);a,x=step(d,U[:l])
 if r==l:return
 old=U[l:r]
 rng=np.random.default_rng(6600+list(POSES).index(k))
 def candidates():
  yield old
  for b in [1,3,6,9,12,20,26,31,33,41,48,58]:
   yield np.vstack([np.tile(m.key_ctrl[0],(b,1)),old])
  for c,j in routes.items():
   if j['rise_start']<=j['turn_start'] or c==k:continue
   yield commands[c][j['turn_start']:j['rise_start']]
  for j in range(100):
   q=old.copy();q[:34]+=np.interp(np.arange(34),[0,12,20,33],[0,1,.6,0])[:,None]*rng.normal(size=(1,15))*np.array([.2,.2,1,1,.35,.5,.6,.1,.1,0,.2,.2,.8,.5,.4])*RAD*[.1,.2,.5,1,1.5][j%5];yield np.clip(q,*m.actuator_ctrlrange.T)
 good=[]
 for i,v in enumerate(candidates()):
  w=copy.copy(d);z,t=step(w,v)
  err=np.linalg.norm(fwd(w.qpos[3:7])-[-.936,0,.354])
  if err>.06 or np.linalg.norm(w.qvel)>.12 or z[8]>1e-6 or t[:,3:].max()>0 or z[2]>7.85:continue
  z,t=step(w,U[r:])
  e,h,b,om=metrics(m,w)
  if e>.08 or abs(h-.20333)>.01 or b>.058 or om>.4 or z[8]>1.e-6:continue
  good.append((i,np.vstack([U[:l],v,U[r:]]),max(t[:,3:].max(0))))
  if len(good)>=5:break
 print(k,[(a,len(b),round(c,3))for a,b,c in good],flush=True)
 np.savez_compressed(here/(k+'_picks.npz'),**{str(a):b for a,b,c in good})
if __name__=='__main__':
 with Pool(5)as pool:pool.map(replan,['back','fb','fl','left','fr','right'])
