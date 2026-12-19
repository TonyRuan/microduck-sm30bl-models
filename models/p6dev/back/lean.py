from pathlib import Path
import sys,copy,os,time
B=Path(__file__).resolve().parent
P=(B/'../../p5dev/MicroDuck_P5').resolve()
sys.path.insert(0,str(P))
from fast import *
from multiprocessing import Pool
def init(case='back',source=None):
 global m,d,u0,ref,buf
 m=load() if source is None else mj.MjModel.from_xml_path(str(source))
 buf=np.empty((20,8))
 d=setup(m,case)
 for i in range(100):fast(m,d,d.ctrl,buf)
 u0=d.ctrl.copy();ref=u0/RAD;ref[9]=1
 if source and case=='back':print(fwd(d.qpos[3:7]))
def path(x,tn=11):
 a=ref.copy();A=[]
 for block in x.reshape(-1,12):
  b=ref.copy()
  b[[0,1,2,3,4,5,6,10,11,12,13,14]]=[0,4,-1,-24,5,-25,5,0,-1,1,24,-5]+block*[13,11,39,34,31,13,26,13,8,39,34,31]
  b=np.maximum(m.jnt_range[1:,0]/RAD+3,np.minimum(b,m.jnt_range[1:,1]/RAD-3));b[9]=1
  b=np.clip(b,[-6,-7,-46,-75,-48,-45,-42,-2,-2,.8,-6,-6,-51,-38,-60],[6,7,51,38,60,-5,43,2,2,2,6,6,46,75,48])
  b[2]=min(b[2],106+b[3]);b[12]=max(b[12],-106+b[13])
  A.extend(np.linspace(a,b,tn+1)[1:]);a=b
 return np.array(A)*RAD
def trial(x,details=False):
 h=copy.copy(d);p=path(x);s=[];vv=[];mx=hit=0
 for i,u in enumerate(p):
  fast(m,h,u,buf);z=fwd(h.qpos[3:7]);s.append(z)
  mx=max(mx,buf[:,1].max()/RAD);hit=max(hit,buf[:,5].max())
  if details and i%3==2:print(i,np.round(z,3),np.round(h.qvel[3:6],2),round(mx,2),round(hit),np.round(h.qpos[7:]/RAD,1))
 s=np.asarray(s);a=np.unwrap(np.arctan2(s[:,1],s[:,0]));a=np.abs(a)
 cost=-65*min(np.pi,a.max())-10*a[-1]-6*a.mean()+2*mx+.02*hit
 return float(cost),float(a.max()/RAD),float(mx),float(hit),z
if __name__=='__main__':
 import cma
 tag=sys.argv[1];init()
 cfg={'seed':int(sys.argv[2]),'popsize':18,'verbose':-9}
 es=cma.CMAEvolutionStrategy(np.zeros(12*int(sys.argv[3])),.85,cfg)
 best=999;t=time.time()
 with Pool(3,initializer=init) as pool:
  for g in range(int(sys.argv[4])):
   X=es.ask();Y=pool.map(trial,X,chunksize=1);es.tell(X,[y[0] for y in Y]);i=np.argmin([y[0] for y in Y])
   if Y[i][0]<best:
    best=Y[i][0];np.save(tag,X[i]);print(g,round(time.time()-t,1),np.round(Y[i][:4],2),np.round(Y[i][4],3),flush=True)
