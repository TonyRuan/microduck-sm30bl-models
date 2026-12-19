from verify import *
import ctypes as ct,copy
from multiprocessing import Pool
lib=ct.CDLL(str(P6.parent.parent/'p5dev/MicroDuck_P5/tick.so'));tick=lib.tick;tick.argtypes=[ct.c_void_p]*4+[ct.c_double,ct.c_int];tick.restype=None
def step(m,d,u,buf):
 tick(m._address,d._address,u.ctypes.data,buf.ctypes.data,LIMIT,0)
def prefix(s):
 path=(P6/'tests' if s!='fb' else P6.parent/'raw')/s
 j=read(path.with_suffix('.json'));a=np.load(path.with_suffix('.npz'))
 n=j['rise_start'];n=int(np.where(a['phase']=='stop')[0][0])if n is None else n
 return a['ctrl'][:n],a['qpos'][n*20-1],j
def init(s):
 m=load();p,q0,j=prefix(s);d=setup(m,s)
 T=np.empty((len(p),20,8))
 for i,u in enumerate(p):step(m,d,u,T[i])
 print(s,len(p),'initial',np.max(abs(q0-d.qpos)),np.round(fwd(d.qpos[3:7]),5),'overWait',T[100:,:,1].max(initial=0)/RAD,flush=True)
 return m,d
def score(m,h,x):
 T=np.empty((len(x),20,8));Q=np.empty((70,15))
 for i,u in enumerate(x):
  step(m,h,u,T[i])
  if i<70:Q[i]=h.qpos[7:]/RAD
  if i==72 and fwd(h.qpos[3:7])[0]>-.3:return None
 z=fwd(h.qpos[3:7]);v=T[:,:,6].max();over=T[:,:,1].max()/RAD
 hit=np.max(np.convolve(T[:,:,5].ravel(),np.ones(5)/5,'valid'))
 err=np.linalg.norm(z-[-.938,0,.347]);vel=np.linalg.norm(h.qvel)
 cad=max(max(np.minimum(Q[:,0]-1.5,Q[:,1]-14.5)),max(np.minimum(-Q[:,0]-2.,Q[:,1]-17.5)),max(Q[:,0]+Q[:,1]*.6-16.),max(-Q[:,7]-8.5))
 cost=err*100+max(cad,0)*10+max(v-7.63,0)*30+over*300+hit*.016+max(0,vel-.06)*12
 return np.array([cost,err,cad,v,over,hit,vel,*z])
def trial(s):
 m,d=init(s);x=np.load(ROOT/'deliver/back_roll.npy');buf=np.empty((20,8));ref=m.key_ctrl[0].copy()
 best=100000
 for i in range(60):
  if i: step(m,d,ref,buf)
  y=score(m,copy.copy(d),x)
  if y is None:continue
  if y[0]<best:
   best=y[0];print(s,i,np.round(y,3),flush=True);np.save(s+'_path',np.vstack([np.tile(ref,(i,1)),x]))
  if best<4 and y[2]<=.3 and y[3]<7.63 and y[4]==0:break
if __name__=='__main__':
 with Pool(3)as pool:pool.map(trial,['left','right','fl','fr','fb'])
