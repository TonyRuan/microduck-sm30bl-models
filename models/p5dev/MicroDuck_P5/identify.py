from fast import *
from track import *
from evaluate import model
from multiprocessing import Pool
import time
def begin(m,case,w=100):
 d=setup(m,case);buf=np.empty((20,8));u=d.ctrl.copy()
 for i in range(w):fast(m,d,u,buf)
 return d
def fit(args):
 case,trace,jitter,rd=args
 m=load();d=begin(m,case);buf=np.empty((20,8));u0=m.key_ctrl[0].copy()
 Y=d.qpos.copy()
 U=list(trace)+[u0]*35
 state=[];obs=[];jac=[];ref=[];r=np.random.default_rng(147);B=100
 e=np.r_[.05,np.ones(3),np.full(15,.7),np.full(3,.6),np.full(3,2.2),np.full(15,4.),np.ones(15)*2.5]
 h=mj.MjData(m)
 for i,u in enumerate(U):
  u=np.ascontiguousarray(u)
  states=observe(d);state.append(states);ref.append(d.qpos.copy())
  rows=np.empty((B,55));out=np.empty((B,40));samples=r.normal(size=(B,55))*e*jitter
  for j,a in enumerate(samples):
   mj.mj_copyData(h,m,d);v=np.zeros(21);v[2:]=a[:19]
   mj.mj_integratePos(m,h.qpos,v,1.0);h.qvel[:]+=a[19:40]
   cmd=u+a[40:]
   rows[j,:40]=observe(h)-states;rows[j,40:]=a[40:]
   fast(m,h,cmd,buf)
   out[j]=observe(h)
  fast(m,d,u,buf)
  mat=rows/e;rhs=(out-observe(d))/e[:40]
  coeff=np.linalg.solve(mat.T@mat+np.eye(55)*rd,mat.T@rhs)
  jac.append((coeff*e[None,:40]/e[:,None]).T)
 print(case,jitter,'end',np.round(metrics(m,d),4),flush=True)
 return dict(state=np.stack(state),command=np.stack(U),jac=np.stack(jac),qpos=np.stack(ref))
def gains(data,rho,alpha=1.):
 # Height, projected gravity, joint error, linear and angular velocities and joint speeds.
 Q=np.diag(np.r_[100.,np.full(3,9.),np.full(15,.45),np.full(3,.48),np.full(3,.065),np.full(15,.009)])
 R=rho*np.eye(15);P=Q*8;res=[]
 for J in data['jac'][::-1]:
  A=J[:,:40];B=J[:,40:]
  K=np.linalg.solve(R+B.T@P@B,B.T@P@A)
  res.append(K);M=A-B@K;P=Q+alpha*(M.T@P@M+K.T@R@K)
  P=(P.T+P)/2
 return np.stack(res[::-1])
def source(case):
 p=D/'policies'/(case+'.npy')
 if p.exists():return np.load(p)
 sys.path.insert(0,str(D/'policies'))
 from back_policy import Controller
 m=load();d=begin(m,case);ctl=Controller(m);ctl.reset(d);buf=np.empty((20,8));seq=[]
 for i in range(145):
  u=np.ascontiguousarray(ctl.act(d));fast(m,d,u,buf);seq.append(u.copy())
 return np.stack(seq)
if __name__=='__main__':
 tag=sys.argv[1];jobs=[(case,source(case),jitter,.3)for case in sys.argv[2:]for jitter in [.00045,.0025]]
 with Pool(4)as pool:
  for (case,U,j,r),data in zip(jobs,pool.imap(fit,jobs)):
   np.savez_compressed(D/'logs'/(tag+case+str(j)+'.npz'),**data)
