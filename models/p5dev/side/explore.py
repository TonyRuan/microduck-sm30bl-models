from reflex import *
def search(seed):
 m=build(XML);d=setup(m,'fr')
 rng=np.random.default_rng(seed)
 lo=np.array([-6,-9,-12,-38,-28,-13,-29,-45,-34,-7,-6,2,7,13,10])
 hi=np.array([9,8,54,75,44,52,50,14,45,5,6,23,16,28,22])
 mu=(lo+hi)*.5;sd=(hi-lo)/3.
 if seed==3:
  z0=np.loadtxt('frr.log');mu=z0[np.argmin(z0[:,2]),-15:]
  mu[2]=21;mu[3]=61;mu[8]=35
 for j in range(11):
  pop=np.clip(mu+rng.normal(size=(65,15))*sd,lo,hi);all=[]
  for i,z in enumerate(pop):
   u=reflex(m,d,z,1)
   o=trial(m,copy.copy(d),u[:36])
   err=np.maximum(m.jnt_range[1:,0]-o[:,7:22],o[:,7:22]-m.jnt_range[1:,1])/R
   err[:,9]-=.05
   e=err.max(0);f=o[:,58];P=np.convolve(f,np.ones(5)*.2,'valid').max()
   u0=up(o[-1,3:7]);speed=abs(o[:,28:43]).max();dist=np.linalg.norm(u0-[.72,.63,-.29])
   cost=50*dist+.11*P+f.max()*.015+np.maximum(0,e+[.3]*9+np.zeros_like(e)if False else e+np.array([.25]*9+[0]+[.25]*5)).sum()*64+max(0,speed-7.6)*1.2+max(0,np.max(abs(np.diff(u,axis=0)))/R-6)*3
   all.append(cost)
   print(j,i,round(cost,5),round(P,2),round(f.max(),2),round(speed,3),round(e.max(),3),e.argmax(),round(dist,3),*np.round(z,7),flush=True)
  elite=pop[np.argsort(all)[:12]];mu=.3*mu+.7*elite.mean(0)
  sd=np.maximum((hi-lo)*.035,.3*sd+.7*elite.std(0))
if __name__=='__main__':search(int(sys.argv[1]))
