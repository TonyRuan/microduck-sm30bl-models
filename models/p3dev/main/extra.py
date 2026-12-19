from init import *
import guard3 as g
from guard3 import np
g.init()
out={}
for name in ['straight','sprint']:
 n,x=g.job((name,np.load(E/('balance_'+name+'.npz'))['qpos'][:,7:]));out[n]=x
write(E/'extra_surfaces.json',out)
