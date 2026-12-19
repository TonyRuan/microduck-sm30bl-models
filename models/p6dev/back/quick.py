import p6 as p,sys
import numpy as np
p.init('../P6/simulation/balance.xml')
x=np.load(sys.argv[1]);a=x.reshape(-1,15);best=1e3
for n in [-.65,-.2,.35,1.,1.4]:
 for h in [-1,0,.7]:
  a[0,5]=n;a[0,6]=h
  y=p.trial(x)
  print(n,h,np.round(y,2))
  if y[0]<best:
   best=y[0];np.save('c_seed',x);np.save('c0',p.create(x))
