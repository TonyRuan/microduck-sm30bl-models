from scan import *
sys.path.insert(0,str(P/'geom'));from cadcheck import Guard
def path(z,m,s,d,hold=43):
 p0=int(round(z[10]));p1=int(round(z[11]));p2=int(round(z[12]))
 goal=target(m,z[:10],s);ref=m.key_ctrl[0]
 u=np.r_[seq(d.ctrl.copy(),goal,p0),np.tile(goal,(p1,1)),seq(goal,ref,p2),np.tile(ref,(hold,1))]
 return u
def quality(m,d,s,z,g=None):
 u=path(z,m,s,d,hold=22)
 o=trial(m,copy.copy(d),u)
 v=score(m,o,s)
 departure=100*np.linalg.norm(v[:3]-[.98389,0,-.17874])
 cost=departure+v[5]*8+np.maximum(0,v[6]-6)*.8+np.maximum(0,v[7]-46)*.045+v[8]+np.maximum(0,-v[4]-.05)*10
 fcl=0
 if g is not None and departure<14:
  for q in o[::55,:22]:
   if g.contacts(q):
    fcl=1;break
  cost+=fcl*30
 return np.r_[float(cost),float(fcl),v]
def run(s):
 m,d=start(s);g=Guard(groups=True)
 rng=np.random.default_rng(2144);ref=m.key_ctrl[0]
 lo=np.array([0,-8,22,3,12,-4,0,-31,-4,-4,13,0,16])
 hi=np.array([10,7,74,61,68,49,18,8,4,6,32,20,36])
 if s>0:hi[0]=8
 mu=np.array([7,-1,59,39,45,15,11,-14,-2,1,21,6,24])
 sd=(hi-lo)/3
 for j in range(14):
  pop=np.clip(mu+rng.normal(size=(44,len(mu)))*sd,lo,hi)
  all=[]
  for i,z in enumerate(pop):
   v=quality(m,d,s,z,g);all.append(v[0])
   print(j,i,*np.round(v,5),*np.round(z,7),flush=True)
  elite=pop[np.argsort(all)[:8]];mu=.3*mu+.7*elite.mean(0)
  sd=np.maximum((hi-lo)*.045,.3*sd+.7*elite.std(0))
if __name__=='__main__':run(int(sys.argv[1]))
