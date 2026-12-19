from ballistic import *
def profile(t,x,rate):
 q0=t.neutral
 v=rate*.02
 # knee command increments vs symmetric crouch, add plantarflexion at end.
 k0,k1,k2,ah,aa,pulse,boost,late,delay,time2,pitch,anklet=x
 tt=np.arange(44)
 knots=[-1,5,6.5,6.51+delay,6.51+delay+time2,6.51+delay+time2+1,26,42]
 knee=np.interp(tt,knots,[0,k0,k0,k1,k2,k2,0,0])
 hip=np.interp(tt,knots,[0,k0*ah,k0*ah,k1*ah+pitch,k2*ah,k2*ah,0,0])
 ankle=np.interp(tt,[-1,5,6.5,6.5+delay-late,6.5+delay,6.5+delay+time2,26,42],[0,k0*aa,k0*aa,k1*aa+anklet,k1*aa+pulse,k2*aa-boost,0,0])
 off=np.zeros((len(tt),15));off[:,2:5]=np.column_stack([hip,knee,ankle]);off[:,12:15]=-off[:,2:5]
 off=np.clip(off*DEG,t.bounds[:,0]-q0,t.bounds[:,1]-q0)
 prev=np.zeros(15)
 for i in range(len(tt)):
  prev=off[i]=prev+np.clip(off[i]-prev,-v*DEG/t.r,v*DEG/t.r)
 return np.clip(t.ctrl+off,*t.m.actuator_ctrlrange.T)
def search(t,rate,name,ng,base=None):
 import cma
 lo=np.array([0,-16,0,.25,.05,0,0,1,4,1,-4,-8]);hi=np.array([30,0,24,.8,.85,25,25,4,11,6,4,8])
 x0=np.array([24,-7,14,.51,.46,14,10,2,7,3,0,0.]) if not base else np.load(base)['x']
 c=cma.CMAEvolutionStrategy((x0-lo)/(hi-lo),.17 if not base else .10,dict(popsize=13,seed=3917,bounds=[0,1],verbose=-9))
 best=-1e9
 for generation in range(ng):
  population=c.ask();zs=[]
  if generation==0:population[0]=(x0-lo)/(hi-lo)
  for z in population:
   x=lo+(hi-lo)*z
   u=profile(t,x,rate);a=t.score(u[:31]);v=a['score'];zs.append(-v)
   if v>best:
    best=v;print(generation,*[round(a[k],3)for k in ['score','out_deg','max_tilt_deg','speed_rad_s','end_tilt_deg']],a['jump'],flush=True)
    np.savez(D/(name+'.npz'),x=x,u=u,rate=rate)
  c.tell(population,zs)
if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser()
 p.add_argument('name');p.add_argument('--xml',type=Path,default=S/'balance.xml');p.add_argument('--rate',type=float,default=240);p.add_argument('--ng',type=int,default=0);p.add_argument('--base');p.add_argument('--ratio',type=float,default=1);p.add_argument('--eff',type=float,default=1);p.add_argument('--derate',type=float,default=1)
 a=p.parse_args()
 t=Test(a.xml,a.ratio,a.eff,a.derate)
 if a.ng:search(t,a.rate,a.name,a.ng,a.base)
 f=D/(a.name+'.npz') if a.ng or not a.base else a.base
 x=np.load(f)['x']
 u=profile(t,x,a.rate)
 for mode in ['hold','linear']:
  path=D/(a.name+'_'+mode)
  stats=t.score(u,tail=72,mode=mode,exact=True,trace=path.with_suffix('.npz'))
  path.with_suffix('.json').write_text(json.dumps(stats,indent=2,allow_nan=False)+'\n');print(mode,{k:v for k,v in stats.items() if k!='axes'})
