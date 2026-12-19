from elastic import *
import cma
def sim(d,U):
 w=copy.copy(d);z,t=step(w,U,True)
 err,h,v,om=metrics(m,w)
 return z,t,np.r_[err,h-.20333,v,om]
def train(pair):
 c,seed,method=pair;rg=np.random.default_rng(8627+seed);u=ref(c)
 d=start(c);first=52;opt[:]=[46,0,0];step(d,u[:first])
 Us=u[first:first+55]
 # Recover reach with elastic support, then decrease the modeled stiffness while optimizing leg timing.
 nodes=np.array([0,4,7,10,14,18,23,28,35,42,49])
 B=np.stack([np.interp(np.arange(len(Us)),nodes,a)for a in np.eye(len(nodes))[1:-1]],axis=1)
 n=B.shape[1]
 weights=np.array([1.,1.4,1.35,2.1,1.6])
 def wave(x):
  Y=Us.copy();delta=(B@x.reshape(n,5))*weights
  Y[:,2:7]=np.clip(Y[:,2:7]+delta*RAD,[-52*RAD,-80*RAD,-49*RAD,-53*RAD,-52*RAD],[72*RAD,49*RAD,74*RAD,16*RAD,53.7*RAD])
  Y[:,12:15]-=delta[:,:3]*RAD
  return slew(Y,u[first-1])
 def score(x,active):
  v=wave(x);z,t,e=sim(d,v)
  err=np.linalg.norm(e*[1.3,4,.65,.13])
  g=np.maximum(0,np.maximum(m.jnt_range[1:,0]-t[:,7:22],t[:,7:22]-m.jnt_range[1:,1]))/RAD
  sat=(abs(t[:,48])>.98066).sum()
  ms=(g[:,5]>.001).sum()
  # Continuation in penalties, retaining foot capture and joint margin.
  s=err*24+max(0,err-.14)*55+abs(e[1])*25+z[7]*.055+z[5]*.001+.008*np.linalg.norm(x)
  r=np.maximum(g-.001,0)
  s+=max(0,z[3]-7.64)*5
  s+=active*(.07*r.sum()+14*z[0]+z[8]*1.3+.009*z[10]+z[11]*2.+.003*ms+.003*sat)
  s+=.0008*np.square(np.maximum(0.,-52-t[:,12]/RAD)).sum()
  s+=.001*np.square(np.maximum(0.,-51.5-t[:,9]/RAD)).sum()
  return s,e,z,v
 schedule=([(7,3,7),(7,0,10),(5.6,0,10),(4.4,0,12),(3,0,12),(1.5,0,10),(0,0,20)] if method==0 else [(7,0,11),(5.5,0,17),(3.,0,17),(0.,0,24)] if method==1 else [(0.,0.,54)])
 x=np.zeros(n*5);bk=99
 for phase,(stiff,hip,gens)in enumerate(schedule):
  opt[:]=[46,stiff,hip]
  best=1e8;anyok=False;bestall=1e8;bx=x.copy()
  es=cma.CMAEvolutionStrategy(x,.68 if method!=2 else 1.3,dict(popsize=10,seed=seed+phase*100,verbose=-9))
  for it in range(gens):
   pop=es.ask()
   if it==0:pop[0]=x.copy()
   vals=[]
   for y in pop:
    val,e,z,U=score(y,1.);vals.append(val)
    if val<bestall:bestall=val;bx=y.copy()
    if val>=best or abs(e[1])>.03 or e[0]>.22:continue
    w=copy.copy(d);stat=step(w,np.vstack((U,u[first+len(U):])))
    er,h,v,r=metrics(m,w)
    if er>.08 or abs(h-.2033)>.011 or v>.06 or r>.42:continue
    anyok=True;best=val;xx=y.copy()
    name='fit%d_%g'%(seed,stiff+.01*hip)
    np.save(here/name,np.vstack((u[:first],U,u[first+len(U):])))
    save(here/(name+'.json'),dict(seed=seed,method=method,c=c,score=best,envelope=opt,z=stat,epoch=it))
   es.tell(pop,vals)
  x=xx if anyok else bx
  print(seed,c,stiff,hip,'best',round(best,3),round(bestall,3),flush=True)
if __name__=='__main__':
 with Pool(6)as pool:pool.map(train,[(c,600+2*i+j,i) for i in range(3)for j,c in enumerate(['prone','ff'])])
