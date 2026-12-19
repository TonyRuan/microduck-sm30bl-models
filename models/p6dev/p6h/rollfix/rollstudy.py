from start import *
import copy,time
m=apparatus({});cap=LIMIT
def advance(d,u):
 d.ctrl[:]=np.clip(u,m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1])
 for j in range(20):
  limit(m,d);support({},d);mj.mj_step(m,d)
CASES=['fr','back','right','fl','left','fb']
def initial(name,i0=36):
 d=setup(m,name);a=Controller(m,d)
 for n in range(500):
  if a.phase=='roll' and a.t-a.start==i0:return d
  u,k=a.act(d);advance(d,u)
def run(d0,seq,i0=36,n=73):
 d=copy.copy(d0);us=[]
 for i in range(i0,n):
  advance(d,seq[i])
  if i in [44,52,60,68,n-1]:us.append(fwd(d.qpos[3:7]))
 return np.array(us)
def states():
 for name in CASES:
  d=initial(name)
  print(name,fwd(d.qpos[3:7]),d.qvel[3:6],flush=True)
  np.savez(P/f'{name}.npz',qpos=d.qpos,qvel=d.qvel,time=d.time,ctrl=d.ctrl,qacc_warmstart=d.qacc_warmstart,qfrc_applied=d.qfrc_applied)
def loadstate(k):
 q=np.load(P/(k+'.npz'));d=mj.MjData(m)
 for attr in q.files:
  if attr=='time':d.time=float(q[attr])
  else:getattr(d,attr)[:]=q[attr]
 return d
def sweep(offset):
 gs=[loadstate(k)for k in CASES]
 from itertools import product
 for a,b in list(product([1.,0.,1.4,.5,-.5,1.8],[1.,0.,1.5,.6,-.5,2.]))[offset::2]:
  seq=U['swing']+a*ADJ['normal']+b*SLOW;now=time.time()
  outcomes=np.array([run(d,seq)for d in gs]);print(a,b,(outcomes[:,-1,0]).round(2),round(time.time()-now,2),flush=True)
if __name__=='__main__':
 if len(sys.argv)==1:states()
 else:sweep(int(sys.argv[1]))
