from shortlist import *
X=np.r_[np.eye(3),-np.eye(3)]
X=np.vstack([x*y for x in X for y in [1.6,3.2,5.6]])
B25=np.interp(np.arange(140),[24,27,29,35],[0.,1.,1.,0.])[:,None]
def jam(idx):
 m,p,d=loadinit(idx);step(m,p,d,R0[:25]);results=[]
 for x in X:
  u=R0.copy();u[:,2:7]+=delta;u[:,12:15]-=delta[:,:3]
  u[:,2:5]+=B25*RAD*x;u[:,12:15]-=B25*RAD*x
  z,t,q=step(m,p,copy.copy(d),u[25:46]);g=gravity(t)
  results.append([t[7,12]/RAD,g[-1,0],np.convolve(z[:,6],np.ones(5)*.2,'valid').max(),z[:,8].max()])
 return np.array(results)
if __name__=='__main__':
 jj=[91,88,75,189,18,136]
 with Pool(3)as pool:y=np.array(pool.map(jam,jj)).transpose(1,0,2)
 for i,a in enumerate(y):
  print(i,X[i],a[:,0].round(1),a[:,1].round(2),'peak',round(a[:,2].max(),1),'max',round(a[:,3].max(),1))
