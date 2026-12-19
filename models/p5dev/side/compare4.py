from vtest3 import *
from reflex import pretarget,reflex
m=build(XML)
for c,s in [('fr',1),('fl',-1)]:
 for j,z in enumerate(np.load('fall'+str(s)+'.npy')):
  d=setup(m,c);ctrl=Controller(m)
  u=reflex(m,d,z,s)
  ref=m.key_ctrl[0].copy();ref[9]=.5*R
  o0=trial(m,d,np.vstack([u,np.tile(ref,(100-len(u),1))]))
  ctrl.reset(d);q=[];start=up(d.qpos[3:7])
  for i in range(340):
   u=ctrl.act(d);q.append(trial(m,d,[u]))
   if ctrl.done or ctrl.failed:break
  o=np.vstack(q);sc=score(m,o,s);sc0=score(m,o0,s);jr=m.jnt_range[1:];err=np.maximum(jr[:,0]-o[:,7:22],o[:,7:22]-jr[:,1])/R
  print(c,j,ctrl.done,len(o),round(start[2],4),round(sc[2],5),round(sc0[6],2),round(sc0[7],1),round(sc[7],1),round(err.max(),3),err.max(0).argmax(),flush=True)
