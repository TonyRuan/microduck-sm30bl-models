from look import *
A={a['tag']:a for a in cases('wide')}
from functools import lru_cache
@lru_cache(None)
def track(k,i):
 a=A[k];m,p,d=setupjob(a);pi=Controller(m,d)
 for j in range(225+i):
  u,_=pi.act(d);step(m,p,d,u)
 assert pi.phase=='roll'
 q=np.load(K/f'out/wide_new/{k}.npz')['qpos'][(225+i)*20-1]
 print(k,i,'dq',max(abs(q-d.qpos)),d.qvel[6:9]/RAD,d.qpos[7:10]/RAD,fwd(d.qpos[3:7]),flush=True)
 return d,pi
def sweep(k,i):
 d,pi=track(k,i);m,p=plant(A[k]);rs=[]
 for j in [1,0,2,3,4,5,10,11,12,13]:
  for mag in [-8,-4,-2,0,2,4,8]:
   w=copy.copy(d);v=pi.seq.copy();v[:,j]+=np.interp(np.arange(len(v)),[i-1,i+1,i+6,i+10],[0,mag,mag,0])*RAD
   z,s,q=step(m,p,w,np.clip(v[i:95],pi.lo,pi.hi),True)
   x=q[:,7:]/RAD;g=gravity(s);idx=x[:,1].argmax();r=[j,mag,x[idx,1],x[idx,0],x[:,7].min(),x[:,8].min(),x[:,8].max(),z[:,:4].max(),z[:,6].max(),*g[-1]]
   rs.append(r)
 print(k,'best',np.array(sorted(rs,key=lambda v:v[2])[:5]).round(2),flush=True)
 np.save(f'{k}{i}',rs)
if __name__=='__main__':
 with Pool(2)as p:p.starmap(sweep,[('fl2',67),('fl5',74),('back2',74)])
