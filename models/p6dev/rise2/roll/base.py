import sys,copy,time,ctypes as ct
from pathlib import Path
B=Path(__file__).resolve().parent
P=B.parents[1]/'P6';A=P/'probe';sys.path[:0]=[str(P),str(A)]
from probe.seat import apparatus
from core import *
from multiprocessing import Pool
f=ct.CDLL(str(B/'kernel.so')).sim
f.restype=None;f.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int]+[ct.c_void_p]*5
def run(m,d,p,x):
 x=np.ascontiguousarray(x,np.float64);n=len(x)
 assert x.shape==(n,15) and p.shape==(7,) and p.dtype==np.float64 and m.nq==22
 o=np.empty(13);t=np.empty((20*n,6));q=np.empty((20*n,23))
 f(m._address,d._address,n,x.ctypes.data,o.ctypes.data,t.ctypes.data,p.ctypes.data,q.ctypes.data)
 return o,t,q
def jobs():
 yield dict(name='nominal')
 for k in ('holdout','stress','blind'):
  for z in read(A/'runs'/(k+'.json')):
   if z['case']=='back':yield dict(name=k+'_'+z['tag'][-1],**{u:z[u]for u in ['g','mu','lag','ratio','pitch','roll']})
J=list(jobs())
U=np.load(A/'commands.npz')['back']
old=U[100:-140];prep=U[:100]
def prepare(j):
 m=apparatus(j);p=np.array([55.025,54.025,355.,355.,.43,j.get('lag',0),LIMIT*j.get('ratio',1)])
 d=setup(m,'back',j.get('pitch',0),j.get('roll',0))
 o,t,q=run(m,d,p,prep)
 return m,d,p
def up(q):
 w,x,y,z=np.asarray(q)[...,3:7].T
 return np.stack([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)],axis=-1)
def score(d,o,t,q):
 h=fwd(d.qpos[3:7]);err=np.linalg.norm(h-[-.936,0.,.354]);v=np.linalg.norm(d.qvel)
 x=q[::4,7:22]/RAD
 cad=max(0,max(np.minimum(x[:,0]-1.9,x[:,1]-14.5)),max(np.minimum(-x[:,0]-2.5,x[:,1]-17.5)),max(x[:,0]+x[:,1]*.6-16.),max(-x[:,7]-8.5))
 head=np.max(np.convolve(q[:,-1],np.ones(5)/5,'valid'))
 forces=max(o[8],t[:,3:].max())
 arm=bool(err<.046 and v<.12)
 good=bool(arm and forces<.01 and o[2]<SPEED+1e-6 and o[3]<SPEED+1e-6)
 return dict(up=h,err=err,qvel=v,ready=arm,clean=good,head5=head,stop=forces,speed=o[2],drive=o[3],cad=cad,energy=o[7])
def sim(start,x):
 m,d0,p=start;d=copy.copy(d0);o,t,q=run(m,d,p,x)
 return score(d,o,t,q),q
def baseline(i):
 start=prepare(J[i]);m,d,p=start;z,q=sim(start,old)
 print(i,J[i]['name'],round(fwd(d.qpos[3:7])[2],3),int(z['ready']),int(z['clean']),np.round([z[k]for k in ('speed','stop','head5','cad')],2),np.round(up(q)[[439,879,1099,-1],0],2),flush=True)
 return z
if __name__=='__main__':
 with Pool(2)as pool:rows=pool.map(baseline,range(len(J)))
 save(B/'baseline.json',rows)
