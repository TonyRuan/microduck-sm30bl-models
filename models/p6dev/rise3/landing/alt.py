from finalright import *
def alter(n):
 u=custom(1)
 b=np.interp(np.arange(100),[19,22,26,31],[0,1,1,0])
 vals=[[0,0,0,0],[-4,0,0,0],[-9,0,0,0],[-3,-4,0,0],[-3,4,0,0],[0,0,4,0],[0,0,-4,0],[0,0,0,-4],[0,0,0,4],[-3,-4,0,4],[-4,0,5,4],[-4,0,-4,-4],[-5,2,4,-4]]
 u[:,10:14]+=np.outer(b,np.array(vals[n])*RAD)
 for i in range(19,34):u[i]=u[i-1]+np.clip(u[i]-u[i-1],-7.55*RAD,7.55*RAD)
 return u
@lru_cache(None)
def state(i):
 k='fr';m,p,d=setupjob(data(k)[i]);step(m,p,d,custom(1)[:20]);return d
def bench(i,u):
 k='fr';d=copy.copy(state(i));m,p=plant(data(k)[i]);z,t,q=step(m,p,d,u[20:36],True);Q=q[:,7:]/RAD
 return [Q[:,10].max(),Q[:,11].max(),-Q[:,11].min(),z[:,:4].max(),z[:,8].max(),max(np.convolve(z[:,6],np.ones(5)/5,'valid')),*gravity(t)[-1]]
def opt():
 for n in range(13):
  u=alter(n)
  rows=np.array([bench(i,u)for i in [7,23,15,16,17,18,19,20,21,22,0,3,4,5,9,12,13]])
  print(n,rows.max(0).round(2),rows.min(0)[6:].round(3),flush=True)
def verify(n):
 u=alter(n)
 for i in [23]+list(range(15,23)):ver(('fr',i,n,u))
if __name__=='__main__':
 if len(sys.argv)==1:opt()
 else:
  for n in sys.argv[1:]:verify(int(n))
