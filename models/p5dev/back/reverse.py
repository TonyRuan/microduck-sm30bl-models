from eval6 import *
import eval6 as E
def trajectory(v):
 offset,until,roll,yaw,r,hip,knee,ankle,neck,head=v
 x=np.array([[n,340.,*u[2:7]/RAD,0.,0.]for u,n in old()])
 for i in range(6,10):
  t,xrate=x[i,:2]
  x[i,1]=r
  x[i,2:7]+=[hip,knee,ankle,neck,head];x[i,2:7]=np.clip(x[i,2:7],[-51,-84,-53,-53,-50],[80,35,72,12,50])
 seq=[]
 for j,row in enumerate(x[:10]):
  if 6<=j<=8:row[-2:]=[yaw,roll]
  seq.append(row)
 z=motion(seq)
 z[:int(offset),0:2]=E.ref[:2]
 z[:int(offset),10:12]=E.ref[10:12]
 z[int(until):,0:2]=E.ref[:2]
 z[int(until):,10:12]=E.ref[10:12]
 z[:,9]=3*RAD
 return z
def test(v):
 m,d=E.m,E.d
 u=trajectory(v)
 mj.mj_setState(m,d,E.x0,st)
 a=solve(u)
 q=a[-1];s=np.max(a[:,:7],axis=0)
 ang=a[:,8];h=a[:,10];c=a[:,11];roll=abs(a[:,9])
 score=ang+.45*h+.55*c-3*roll
 mx=np.argmax(score)
 return [*v,score[mx],mx,*a[mx,[8,9,10,11,16,18,19,20,21,22]],*s]
if __name__=='__main__':
 rng=np.random.default_rng(141)
 pop=rng.uniform([28,59,-9,-4,250,-6,-4,-7,-10,-10],[49,82,-1,6,356,10,7,7,8,10],size=(580,10))
 pop[:80,4:]=[340,0,0,0,0,0]
 pop[0,:]=[0,0,0,0,340,0,0,0,0,0]
 with Pool(3,initializer=restore)as pool:
  samples=list(pool.imap(test,pop[:120],chunksize=2))
  for j in range(3):
   out=np.asarray(samples);np.save('rev'+str(j),out)
   for row in out[np.argsort(-out[:,10])[:3]]: print(j,np.round(row,1),flush=True)
   if j<2:samples.extend(pool.imap(test,pop[120+210*j:120+210*(j+1)],chunksize=2))
