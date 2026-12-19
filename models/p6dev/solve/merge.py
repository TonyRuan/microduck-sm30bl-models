from sim import *
from transfer import propose
from track import observe
def plan(c,variant=None):
 p=here.parent/'back'
 if c in ('ff','prone','back'):
  V=np.tile(st,(100,1));l=100
 else:
  path=(here.parent/'raw' if c=='fb'else K/'tests')/c
  x=read(path.with_suffix('.json'));z=np.load(path.with_suffix('.npz'))
  l=x['rise_start'];l=l if l else int(np.where(z['phase']=='stop')[0][0])
  V=z['ctrl'][:l]
 if c not in ('ff','prone'):
  name=variant or ('deliver/back_roll'if c=='back' else (c+'_path'if c=='fr'else c+'_best'))
  V=np.vstack((V,np.load(p/(name+'.npy'))))
 return V,l
def replay(c,V):
 d=setup(m,c);z=step(d,V)
 return d
def outcome(d,U):
 w=copy.copy(d);z,t=step(w,np.vstack((U,np.tile(st,(50,1)))),True)
 e,h,v,r=metrics(m,w)
 good=bool(e<.0872 and abs(h-.2033)<.012 and v<.06 and r<.45)
 return dict(ok=good,err=[e,h,v,r],peak=z[8],over=z[0],hip=z[11],neck=z[12],sums=z[10],speed=z[3],step=abs(np.diff(U,axis=0)).max()/RAD,energy=z[7])
def basic(case):
 c,var=case;V,l=plan(c,var)
 name=c if var is None else var
 save(here/(name+'_prefix.json'),dict(case=c,prefix=l,turn=len(V)-l))
 np.save(here/(name+'_prefix'),V)
 d=replay(c,V)
 a=state(d)
 print(name,len(V),np.round(a,2),'roll',round(fwd(d.qpos[3:7])[1],4),flush=True)
 choices=[]
 for key,u in [('prone', ref('prone')),('ff',ref('ff'))]:
  y=outcome(d,u)
  if y['ok']:choices.append((key,u,y))
 for j in range(4):
  if choices:break
  u=propose(m,d,'prone',seed=301+791*j,beam=4+j//2,tries=9+j,L=6 if j!=2 else 5)
  if u is None:continue
  y=outcome(d,u)
  print(name,j,y['ok'],round(y['over'],3),round(y['peak'],3),flush=True)
  if y['ok']:choices.append(('traj'+str(j),u,y))
  if not y['ok']:
   v=np.vstack((u[:52],ref('prone')[52:]))
   y=outcome(d,v)
   if y['ok']:choices.append(('mix'+str(j),v,y))
 if choices:
  key,U,y=min(choices,key=lambda x:x[2]['over']+x[2]['peak']*.1)
  print(name,key,y,flush=True)
  np.save(here/(name+'_active'),U)
  save(here/(name+'_active.json'),dict(key=key,**y))
if __name__=='__main__':
 with Pool(min(4,len(sys.argv)-1))as pool:pool.map(basic,[(z.split(':')[0],z.split(':')[1]if ':'in z else None)for z in sys.argv[1:]])
