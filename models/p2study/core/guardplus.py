import guard as g
from package import *
g.init()
z=read(E/'surface_checks.json')
for name,p,s in [('cadence320',E/'balance_run80.npz',1),('leap_hold',D/'launch/hold.npz',4),('leap_linear',D/'launch/linear.npz',4)]:
 k,q=g.job((name,np.load(p)['qpos'][::s,7:]));z[k]=q
save(E/'surface_checks.json',z)
