from jamfit import *
import jamfit
from brake import Brake
def cmp(arg):
 k,xs=arg;row=jamfit.curr[k];m,p,d=reload(row);res=[]
 for x in xs:
  w=copy.copy(d);b=Brace();r=Brake();a=add(x);Z=[];X=[]
  for t in range(16,140):
   u=b.step(w,t,U['rise'][t])+a[t]
   z,s,q=step(m,p,w,[np.clip(r.step(w,t,u),*m.actuator_ctrlrange.T)])
   Z.append(z);X.append(s)
  z=np.vstack(Z);s=np.vstack(X);g=gravity(s);ang=s[:,13].min()/RAD
  res.append([int(abs(g[-1,0]-.21)>.08),peak(z[:,6]),z[:,:4].max(),z[:,8].max(),-ang,g[73,0],g[-1,0]])
 return res
if __name__=='__main__':
 a=np.load('jamfit.npz');Y=a['ys'];i=np.argsort(Y[:,:,0].mean(1)+.3*Y[:,:,0].max(1))[:15]
 X=a['xs'][i]
 keys='ff5 fb3 fr0 fr3 left4 right5 fb2 fl3'.split()
 with Pool(5,initializer=init)as p:y=np.array(p.map(cmp,[(k,X)for k in keys])).transpose(1,0,2)
 for idx,b in zip(i,y):
  print(idx,int(b[:,0].sum()),"max",b.max(0)[1:5].round(2),b[:,5].round(2))
 np.savez('jam_ranks',ys=y,indices=i,keys=keys)
