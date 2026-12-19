from base import *
def init():
 global cache
 cache={}
def candidates(i):
 if i not in cache:cache[i]=prepare(J[i])
 return cache[i]
def motion(x):
 q=old.copy()
 t=np.arange(len(q));p=np.interp(t,[0,11,21,33],[0.,1.,.6,0.])
 q[:,[1,2,3,5,6,12,13,14]]+=p[:,None]*(x[:8]*[.45,2,2,2,3,2,2,1])*RAD
 p=np.interp(t,[33,44,56,64,78],[0,1,1,.7,0])
 q[:,[0,1,2,3,5,6,7,8,12,13]]+=p[:,None]*(x[8:18]*[1,1,4,4,4,4,1.5,2,2,3])*RAD
 p=np.interp(t,[53,63,70,78],[0,1,1,0])
 q[:,[5,6,7,8,2,3]]+=p[:,None]*(x[18:24]*[6,7,2,4,5,5])*RAD
 return q
def worker(job):
 i,x=job;q=motion(x);m,d,p=candidates(i)
 h=copy.copy(d);o,t,v=run(m,h,p,q[:95]);z=score(h,o,t,v)
 y=up(v);xend=np.mean(y[-120:,0])
 l=100*max(0,xend+.85)+20*max(0,y[1119,0]+.46)+3*max(0,y[919,0]+.2)
 l+=min(8.,z['stop']*3)+max(0,z['speed']-7.61)*1.5+z['cad']*2+z['head5']*.013
 return np.array([l,xend,z['stop'],z['speed'],z['head5'],z['cad'], y[1119,0]])
def runsearch(kind,ids,iters,seed,workers):
 rng=np.random.default_rng(seed);xs=[];ys=[];t=time.time()
 for g in range(iters):
  if g==0:x=np.zeros(24)
  elif g<20 or rng.random()<.12:x=rng.normal(size=24)*np.r_[np.ones(8)*1.4,np.ones(16)]
  else:
   y=np.array(ys);ii=np.argsort(np.mean(np.minimum(y[:,:,0],28.),axis=1)+np.mean(y[:,:,0],axis=1)*.12)
   x=xs[rng.choice(ii[:min(g,6)])]+rng.normal(size=24)*rng.uniform(.07,.9)
  if g%4==1:x[8:]=0
  xs.append(x);res=workers.map(worker,[(j,x)for j in ids],chunksize=1);ys.append(res)
  y=np.array(ys);ix=np.argmin(np.mean(np.minimum(y[:,:,0],28.),axis=1)+np.mean(y[:,:,0],axis=1)*.12)
  if g%6==0 or ix==g:
   np.savez(kind,x=xs,y=y,ids=ids)
   print(kind,g,round(time.time()-t,1),ix,np.round(y[ix,:,:4],2),flush=True)
if __name__=='__main__':
 with Pool(2,initializer=init)as pool:
  runsearch('zneg',[2,3,6,9,14],60,403,pool)
  runsearch('zpos',[5,11,12,7,10,0],90,704,pool)
