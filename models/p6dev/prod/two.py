import arrange as a,common as b,slice as s
from pathlib import Path
p=b.K/'probe'
a.L=p/'plates'
a.D=s.D=b.D.parent/'replica'
s.E=p/'checks'
for x in [a.L,a.D/'bed/print',a.D/'tmp',s.E/'slicing']:x.mkdir(exist_ok=True,parents=True)
b.copy(b.D/'slice.mjs',a.D/'slice.mjs')
a.out=lambda k:(p/'print'/(k+'.stl'))if (p/'print'/(k+'.stl')).exists()else b.out(k)
for k in ['07_legs','08_neck']:
 a.plates[k+'_seat']=a.plates[k];j=k+'_seat';r=a.make(j);a.verify(j)
 b.write(p/'checks'/(j+'.json'),r);t=s.sliceone(j)
 print(j,t['mass'],t['total_g'],t['bounds_xy'],t['skips'])
