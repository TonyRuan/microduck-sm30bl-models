from momentum import *
def candidates():
 x=np.load('impulse.npz')
 a=x['xs'];b=x['ys'];y=b[:,:,0].mean(1)+.2*b[:,:,0].max(1)
 indices=np.argsort(y)[:6]
 return dict(base=U,average=wave(x['mean']),**{'t'+str(k):wave(a[k])for k in indices})
def compare(j):
 i,us=j
 if i not in memory:memory[i]=begin(jobs[i])[-1]
 a=jobs[i];m,p=plant(a);d=memory[i];vals=[]
 for u in us:
  w=copy.copy(d);z,t,_=step(m,p,w,u[:94]);g=gravity(t)
  vals.append([float(g[-1,0]<-.86 and abs(g[-1,1])<.3),*g[-1],z[:,3].max(),max(np.convolve(z[:,6],np.full(5,.2),'valid')),z[:,8].max(),g[33,0],g[44,0],g[53,0],g[68,0]])
 return np.array(vals)
def init():
 global memory
 memory={}
if __name__=='__main__':
 us=candidates()
 with Pool(5,initializer=init)as pool:
  ids=[0,6,10,17,24,26,33,36,41,49,53,59,63,68,72,*range(75,80)]
  y=np.array(pool.map(compare,[(i,list(us.values()))for i in ids],chunksize=1))
 for k,v in enumerate(us):
  a=y[:,k];print(v,int(a[:,0].sum()),int(np.sum((a[:,0]==1)&(a[:,4]<.01))),np.percentile(a[:,[4,5,6]],75,axis=0).round(2),a[:,8:].mean(0).round(2),flush=True)
 np.savez('rolltest',ids=ids,y=y,names=list(us),u=np.array(list(us.values())))
