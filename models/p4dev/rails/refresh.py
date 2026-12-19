from check import *
from contour import calc
s=D/'deliver';ms=setup(s);g=None
cases=read(s/'checks/trial.json')
checks=dict()
for k in ('ff','fb','prone','back'):
 f=D.parent/'recovery/results'/(k+'.npz')
 if cases.get(k,{}).get('source_sha256')!=sha(f):
  if g is None:g=Guard()
  stamp=sha(f);q=np.load(f)['qpos']
  cases[k]=dynamic(g,q,ms)
  assert sha(f)==stamp
  cases[k]['source_sha256']=stamp
 checks[k]=calc(s,k,f)
save(s/'checks/trial.json',cases);save(s/'checks/contour.json',checks)
