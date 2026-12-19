from explore import *
from itertools import product
def runparam(data,params):
 a,b,c,d,e=params
 delta=RAD*np.interp(np.arange(140),[14,24,30,38],[0,1,1,0])[:,None]*np.eye(15)[[2,3,11]].T.dot([a,b,c])[None,:]
 seq=U['swing']+delta
 res=[]
 for state in data:
  q=copy.copy(state)
  adjusted=seq.copy()
  for i in range(4,111):
   g=fwd(q.qpos[3:7])
   if i==36:
    slow=g[0]>.267
    if slow:adjusted+=d*ADJ['normal']+e*SLOW
   if i==38 and not slow:
    if float(g[0]-.043*q.qvel[5])>.108:adjusted+=ADJ['normal']
   if i==46 and g[2]>-.07:adjusted[:,8]+=np.interp(np.arange(len(adjusted)),[45,48,52,55],[0,-3.5,-3.5,0])*RAD
   advance(q,adjusted[i])
  res.append(fwd(q.qpos[3:7])[0])
 return np.round(res,2)
if __name__=='__main__':
 q=[loadstate(k+'init')for k in CASES]
 for par in [(a,b,c,1.,e)for a,b,c in [(10,0,0),(7,0,0),(5,0,0),(8,0,4),(5,-3,0),(7,0,2),(10,0,2),(12,0,0),(5,0,4),(4,0,0)]for e in [0.,1.]][int(sys.argv[1])::2]:
  print(par,runparam(q,par),flush=True)
