from merge import *
def choose(c):
 V,l=plan(c) if c in ('ff','prone') else (np.load(here/(c+'_prefix.npy')),read(here/(c+'_prefix.json'))['prefix'])
 d=replay(c,V); us={'prone':ref('prone'),'ff':ref('ff')}
 if (here/(c+'_active.npy')).exists():us['orig']=np.load(here/(c+'_active.npy'))
 for p in sorted(here.glob('fit*.npy')):us[p.stem]=np.load(p)
 pool=[]
 for key,u in us.items():
  y=outcome(d,u)
  if y['ok'] and y['step']<7 and y['speed']<SPEED+1e-5:
   pool.append((y['peak']+.5*y['over']+y['sums']*.001,key,u,y))
 pool.sort(key=lambda x:x[0]);_,key,u,y=pool[0]
 print(c,len(pool),len(V),l,key,np.round([y['peak'],y['over'],y['sums']],3),fwd(d.qpos[3:7]).round(2),flush=True)
 return np.vstack((V,u)),dict(source=key,rise_start=len(V),turn_start=l,end=len(V)+len(u),initial=fwd(setup(m,c).qpos[3:7]))
if __name__=='__main__':
 with Pool(4) as pool: a=pool.map(choose,list(POSES))
 np.savez_compressed(K/'policies/commands.npz',**{c:x[0]for c,x in zip(POSES,a)})
 save(K/'policies/routes.json',{c:x[1]for c,x in zip(POSES,a)})
