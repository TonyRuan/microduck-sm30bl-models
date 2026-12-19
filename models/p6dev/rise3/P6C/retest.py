from jam import *
import pickle
from brake import Brake
pa=[(j,s,b)for j in (2,3,4,5,6)for s in (19,20,21,22,23,24,25)for b in [-4,-2,2,3,5]]
def init2():
 global data
 data=pickle.load(open('jam.pkl','rb'))
def attempt(k):
 row=data[k];m,p,d=reload(row);b=Brace();scores=[]
 base=np.stack([b.step(d,t,U['rise'][t])for t in range(16,70)])
 for j,i,a in pa:
  w=copy.copy(d);v=base.copy();off=np.interp(np.arange(16,70),[i-1,i+2,i+4,i+9],[0,1,1,0])*RAD*a
  v[:,j]+=off
  if j<5:v[:,j+10]-=off
  z,s,q=step(m,p,w,v)
  g=gravity(s)[-1];scores.append([g[0],s[-1,26],z[:,:4].max(),peak(z[:,6]),-s[:,13].min()/RAD])
 return scores
if __name__=='__main__':
 keys='ff5 fb3 fr0 fr3 left4 right5 fb2 fl3'.split()
 with Pool(7,initializer=init2)as p:y=np.array(p.map(attempt,keys)).transpose(1,0,2)
 sc=abs(y[:,:,0]+.34)+.03*y[:,:,2]+.07*np.maximum(y[:,:,4]-50,0)
 for i in np.argsort(sc.mean(1))[:4]:print(pa[i],y[i,:,0].round(2),y[i,:,4].round(1))
 for i,k in enumerate(keys):
  j=sc[:,i].argmin();print(k,pa[j],y[j,i].round(2))
 np.save('again.npy',y)
