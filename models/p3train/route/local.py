from seed import *
import seed
def root(start=8):
 global x,m,lim,initial,pre,target,ref
 seed.init()
 m=seed.m;lim=seed.lim;x=seed.x;pre=start;target=seed.tar;ref=gravity(m.key_qpos[0,3:7])
 initial=copy.copy(seed.initial['fb'])
 for row in x[:pre]:pulse(initial,row)
def pulse(d,row):
 for j in range(round(row[-1]*50)):
  d.ctrl[:]+=np.clip(row[:-1]-d.ctrl,-lim,lim)
  mj.mj_step(m,d,nstep=20)
def test(new):
 d=copy.copy(initial)
 f=0.;typ=0.
 for i in range(pre,len(new)):
  pulse(d,new[i])
  q,v,c,h=target[i];u=gravity(d.qpos[3:7]);du=gravity(q[3:7])-u
  f+=min(2.,6*np.linalg.norm(du)+np.linalg.norm(d.qvel[3:6]-v[3:6])*.2+15*abs(d.qpos[2]-q[2])+.65*np.linalg.norm(d.qpos[7:]-q[7:]))
  if i==10 and d.qpos[2]<.19:return f+25
  if i>=11 and d.qpos[2]<.175:return f+16-i*.8
  if i>=12:typ+=np.linalg.norm(ref-u)*6+abs(d.qpos[2]-.203)*22
 for j in range(30):
  d.ctrl[:]+=np.clip(m.key_ctrl[0]-d.ctrl,-lim,lim)
  mj.mj_step(m,d,nstep=20)
  if d.qpos[2]<.17:return f+5.+typ
 u=gravity(d.qpos[3:7])
 g=np.linalg.norm(u-ref)*12+np.linalg.norm(d.qvel[:6])*1.5+abs(d.qpos[2]-.203)*15
 if g<2:return g-50+f*.03
 return g+typ
def optimize(n=400):
 root();rng=np.random.default_rng(288)
 best=1.e5
 for i in range(n):
  a=x.copy()
  if i<80:
   j=i%10
   a[8,[1,2,3,4,5,6,11,12,13,14][j]]+=DEG*[-1,1,-3,3,-.3,.3,6,-6][i//10]
  else:
   for k in range(8,rng.integers(9,12)):
    a[k,[1,2,3,4,5,6,11,12,13,14]]+=rng.normal(size=10)*DEG*rng.uniform(.1,3.)
  f=test(a)
  if f<best:
   best=f;save('local_fb.json',dict(x=a,source='fb',score=f));print(i,round(f,3),flush=True)
  if f<0:break
if __name__=='__main__':optimize()
