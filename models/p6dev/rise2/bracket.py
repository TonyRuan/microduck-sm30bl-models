from finishroll import *
def candidates():
 a=np.load('tail.npz');b=a['ys'][:,:,0];order=np.argsort(b.mean(1)+.13*b.max(1))[:5]
 opts={'raw':B0,'mean':wave2(a['mean']),**{'y'+str(i):wave2(a['xs'][i])for i in order}}
 for tag,u in list(opts.items()):
  for b in [0,1]:
   if b==0:v=u.copy();v[:36]=fix(np.array([7.5,0.,-1.,0.,0.]))[:36];v[36:42]+=fix(np.array([7.5,0.,-1.,0.,0.]))[36:42]-B0[36:42]
   else:v=u
   opts[tag+'x' if b==0 else tag]=v
 return opts
def prefix(a,which):
 k=a['case'];m,p,d=setupjob(a);v=bank[k][:routes[k]['turn_start']]
 if k in ('fr','right') and which!='old':v=np.load('side/'+which+'.npz')[k]
 step(m,p,d,v)
 return m,p,d
def runone(i):
 which='retain';a=jobs[i];m,p,d=prefix(a,which);v=copy.copy(d)
 us=candidates();step(m,p,d,B0[:23]);res=[]
 for tag,u in us.items():
  w=copy.copy(d);z,x,q=step(m,p,w,u[23:96],True);g=gravity(x)
  res.append([int(g[-1,0]<-.84 and abs(g[-1,1])<.33),max(z[:,3]),max(z[:,8]),max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),z[:,:3].max(),max(g[:,1]),min(g[:,0]),np.max(abs(np.diff(u,axis=0)))/RAD])
  if i>=75 or i in [8,21]:np.savez('batch/'+str(i)+'_'+tag+'.npz',qpos=q)
 return np.array(res)
if __name__=='__main__':
 ids=[0,5,7,8,10,14,16,19,21,26,34,36,42,45,54,55,57,60,63,66,70,71,74,75,76,77,78,79]
 Path('batch').mkdir(exist_ok=True)
 with Pool(6)as p:y=np.array(p.map(runone,ids,chunksize=1))
 names=list(candidates())
 for j,k in enumerate(names):
  a=y[:,j];print(k,int(sum(a[:,0])),int(sum((a[:,0]==1)&(a[:,1]<.01))),np.round(np.mean(a[:,1:5],0),2),int(sum(a[-5:,0])),flush=True)
 np.savez('compare2',ids=ids,names=names,y=y,u=list(candidates().values()))
