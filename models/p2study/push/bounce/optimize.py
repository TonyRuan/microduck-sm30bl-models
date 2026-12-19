from bounce import *
import cma
def pulse(t,x,rate=240.):
 v=profile(t,x[:12],rate)
 # bounded triangular one-cycle pulse near flexion
 a,b,c,d=x[12:]
 r=np.arange(len(v))
 dk=a*np.sin(2*np.pi*(r-b)/c)*np.clip((13-r)/2,0.,1.)
 goals=v-t.ctrl
 goals[:,2:5]+=dk[:,None]*np.array([.5,1.,d])*DEG
 goals[:,12:15]=-goals[:,2:5]
 goals=np.clip(goals,t.bounds[:,0]-t.neutral,t.bounds[:,1]-t.neutral)
 prev=np.zeros(15)
 for i in range(len(v)):
  prev=goals[i]=prev+np.clip(goals[i]-prev,-rate*.02*DEG,rate*.02*DEG)
 return t.ctrl+goals
def opt(k=5300,c=3.,h=14.,ng=42,base='final',rate=240.,name='k53',xml=B10):
 t=Rig(build(xml,k,c,h),settle=3.)
 lo=np.array([0,-16,0,.25,.05,0,0,1,4,1,-4,-8,-10.,0.,4.,.1]);hi=np.array([30,0,24,.8,.85,25,25,4,11,6,4,8,10.,8.,14.,.9])
 x0=np.r_[np.load(D.parent/(base+'.npz'))['x'],0,4,7,.5]
 opt=cma.CMAEvolutionStrategy((x0-lo)/(hi-lo),.13,dict(popsize=13,seed=2431,bounds=[0,1],verbose=-9))
 best=-1e9;allx=[]
 for j in range(ng):
  pop=opt.ask();scores=[]
  if j==0:pop[0]=(x0-lo)/(hi-lo)
  for a in pop:
   x=a*(hi-lo)+lo;u=pulse(t,x,rate);z=t.run(u[:33])
   score=z['score'];scores.append(-score);allx.append((score,x))
   if score>best:
    best=score;print(name,j,*[round(z[key],3)for key in ['score','min_mm','max_mm','out_deg','speed_rad_s','end_tilt_deg']],z['jump'],flush=True)
    np.savez(D/(name+'.npz'),x=x,k=k,c=c,h=h,rate=rate)
  opt.tell(pop,scores)
 np.savez(D/(name+'_top.npz'),x=[x for score,x in sorted(allx,key=lambda a:-a[0])[:32]])
 for linear in [False,True]:
  x=np.load(D/(name+'.npz'))['x'];z=t.run(pulse(t,x,rate),exact=True,linear=linear,name=name+('_lin'if linear else '_hold'))
  print(linear,z['jump'],z['out_deg'],z['end_tilt_deg'],z['other_contacts'],flush=True)
if __name__=='__main__':
 import multiprocessing as mp
 mp.set_start_method('fork')
 with mp.Pool(3)as pool:pool.starmap(opt,[(5400,3,14,45,'final',240,'k54'),(4100,3,16,45,'final',240,'k41'),(3000,3,19,45,'final',240,'k30')])
