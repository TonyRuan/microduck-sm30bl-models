from refine import *
D['profiles']=option('q42')
D['swing']=soft
for k,v in D.items():
 assert v.shape[-1]==15
 m=cached(235)
 print(k,np.round(np.maximum(v-m.actuator_ctrlrange[:,1],m.actuator_ctrlrange[:,0]-v).max()/RAD,2),round(abs(np.diff(v,axis=-2)).max()/RAD,2))
np.savez_compressed(root/'P6R/data/control.npz',**D)
