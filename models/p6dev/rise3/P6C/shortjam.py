from pickjam import *
par=[(j,i,a)for j in [6,5,2,3,4]for i in [16,20,24]for a in [-6.,-3.,3.,6.]]
def sweep(k):
 row=jamfit.curr[k];m,p,d=reload(row);b=Brace();scores=[]
 baseline=np.stack([b.step(d,t,U['rise'][t])for t in range(16,70)])
 for j,i,a in par:
  w=copy.copy(d);v=baseline.copy();off=np.interp(np.arange(16,70),[i-1,i+2,i+4,i+9],[0,1,1,0])*RAD*a
  v[:,j]+=off
  if j<5:v[:,j+10]-=off
  z,s,q=step(m,p,w,v)
  g=gravity(s)[-1];scores.append([g[0],s[-1,26],z[:,:4].max(),peak(z[:,6]),-s[:,13].min()/RAD])
 return scores
if __name__=='__main__':
 keys='ff5 fb3 fr0 fr3 left4 right5 fb2 fl3'.split()
 with Pool(6,initializer=init)as p:y=np.array(p.map(sweep,keys)).transpose(1,0,2)
 sc=(abs(y[:,:,0]+.34)+.03*y[:,:,2]+.1*np.maximum(y[:,:,4]-50,0))
 for i in np.argsort(sc.mean(1))[:5]:print(par[i],y[i,:,0].round(2),y[i,:,4].round(1))
 for i,k in enumerate(keys):
  j=sc[:,i].argmin();print(k,par[j],y[j,i].round(2))
 np.save('jshort.npy',y)
