from core import *
from scipy.ndimage import distance_transform_edt as edt,label,find_objects
for k in keys[2:]:
 o,a=grid(k,.5,tm.load_mesh(D/'cad'/f'{k}.stl'))
 core=edt(a)>=4
 mask=(edt(~core)>6)&a
 groups,c=label(mask)
 sizes=np.bincount(groups.ravel())
 for j in np.argsort(-sizes[1:])[:15]:
  ij=np.argwhere(groups==j+1)
  print(k,len(ij)/8,np.round(o+ij.min(0)/2,1),np.round(o+ij.max(0)/2,1))
