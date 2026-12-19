from vtest3 import *
from reflex import pretarget
m=build(XML)
for c,s in [('fr',1),('fl',-1)]:
 for j,z in enumerate(np.load('fall'+str(s)+'.npy')):
  d=setup(m,c);ctrl=Controller(m);name='right'if s>0 else 'left';v=ctrl.options[name]
  a,b,e=map(round,z[-3:]);v['brace_rad']=pretarget(m,z,s).tolist();v['brace_ticks']=[a,max(0,b-a),e]
  ctrl.reset(d);q=[]
  for i in range(380):
   u=ctrl.act(d);q.append(trial(m,d,[u]))
   if ctrl.done or ctrl.failed:break
  o=np.vstack(q);sc=score(m,o,s);jr=m.jnt_range[1:];err=np.maximum(jr[:,0]-o[:,7:22],o[:,7:22]-jr[:,1])/R
  print(c,j,ctrl.done,len(o),round(sc[2],5),round(sc[6],2),round(sc[7],1),round(o[:,58].max()),round(err.max(),3),err.max(0).argmax(),flush=True)
