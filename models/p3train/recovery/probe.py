from replay import *
from geom.floor import model
def exact(p,case=None,sk=0):
 source=p.split('_')[1];a=read(p);m=model(head_guard=True)
 d=setup(m,case or source);run(m,d,d.ctrl,2)
 rate=int(p.split('_')[2]);q=runpath(m,d,a['x'],rate,mouth=3,hold=75,sk=sk)
 np.savez(p+'.npz',qpos=q)
 print('delta',np.max(abs(q[-76]-np.asarray(a['state'][0]))),'hip/knee max',np.max(q[:,9:11],axis=0)/DEG,'end',describe(m,d))
if __name__=='__main__':exact(sys.argv[1],sk=int(sys.argv[2]))
