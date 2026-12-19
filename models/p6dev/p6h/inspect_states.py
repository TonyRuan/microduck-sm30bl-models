from prepare import *
import numpy as np
import sys
for root in [D/'baseline',H]:
 f=root/'out/nominal_new'/sys.argv[1]
 a=np.load(f.with_suffix('.npz'));b=read(f.with_suffix('.json'))
 print(root.name,[(r['t'],r['choice'])for r in b['selection']])
 for j in range(*map(int,sys.argv[2:])):
  i=20*j;qs=np.rad2deg(a['qpos'][i,7:]);u=np.rad2deg(a['ctrl'][j]);t=a['torque'][i]
  print(j,a['phase'][j][:4],(a['qpos'][i,2]*1000).round(), 'q',qs[[2,3,4,5,6]].round().astype(int),'u',u[[2,3,4,5,6]].round().astype(int), 'tau',t[[2,3,4,5]].round(2),'head',int(a['touch'][i,2]))
