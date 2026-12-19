from base5 import *
sys.path.insert(0,str(D/'deliver'))
from back_policy import Controller
if __name__=='__main__':
 m,d=initial();step(m,d,2000)
 pol=Controller(m);pol.reset(d)
 q=[];u=[];q0=d.qpos.copy()
 for i in range(216):
  x=pol.act(d);u.append(x)
  d.ctrl[:]=x
  for _ in range(20):
   step(m,d,1);q.append(d.qpos.copy())
 print('start',q0[2],np.round(up(q0[3:7]),4))
 show(m,d)
 oldz=np.load('candidate8.npz')
 print('target',np.max(abs(np.array(u)-oldz['ctrl'])))
 print('qpos',np.max(abs(np.array(q)-oldz['qpos'])))
