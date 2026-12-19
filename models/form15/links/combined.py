from range import *
from scipy.stats import qmc
# All 1024 ankle/hip/knee corners of walking box + interior Sobol samples of a larger pose envelope, nominal excluded poses retained as comparator.
def samples(n=11):
 axes=[0,1,2,3,4,10,11,12,13,14]
 caps=json.loads((R/'function_first/portable/limits.json').read_text())
 lb=np.array([caps[list(lim)[i]] for i in axes]);limits=np.array([lim[list(lim)[i]]['joint_range_deg'] for i in axes])
 def gen(arr,tag):
  for j,a in enumerate(arr):
   q=np.zeros(15);q[axes]=np.deg2rad(a)
   yield tag,-1,j,q
 yield from gen(itertools.product(*lb),'walk_corner')
 for scale in (2,3):
  lo,hi=(np.mean(lb,axis=1)+np.array([-1,1])[:,None]*np.ptp(lb,axis=1)*scale*.5)
  lo,hi=np.maximum(lo,limits[:,0]),np.minimum(hi,limits[:,1])
  print('factor',scale,lo,hi,flush=True)
  yield from gen(qmc.scale(qmc.Sobol(d=10,seed=20261212).random_base2(n),lo,hi),f'x{scale}')
if __name__=='__main__':
 # Squat motion and left/right simultaneous extremes included within independent samples.
 check=Check()
 choices=[(0,0)]+list(itertools.product((6,8,10,12),(-6,-4,-2,0,2,4)))
 gather=list(samples())
 np.savez_compressed(D/'combined.npz',**{k:np.stack([q for t,_,_,q in gather if t==k])for k in ['walk_corner','x2','x3']})
 r=check.run(choices,gather)
 (D/'combined.json').write_text(json.dumps(r,indent=1))
 def cuts(v,key):return set(x for z in v['hits'].get(key,{}).values()for x in z)
 for v in r['scans']:
  print(v['d_mm'],v['ax_mm'],*[f"{k} {len(cuts(v,k))}/{len(cuts(v,k)-cuts(r['scans'][0],k))}" for k in r['samples']])
