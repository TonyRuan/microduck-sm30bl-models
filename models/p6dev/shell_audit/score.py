from solve import *
import screen,inspect,textwrap
from concurrent.futures import ThreadPoolExecutor
def bench(p,s,dx):
 k=f'head_{s}.stl'
 target=p/f'test{s}_{dx}.json'
 if target.exists():return
 m=tr.load(p/'cad'/k)
 ref=src(s)
 assert np.allclose(ref.bounds,m.bounds,rtol=0,atol=.0001)
 # Match active constrained and load nodes by physical coordinates for all trial and baseline meshes.
 def prepared(mesh,h,side):
  pts,ids,ke,f,free,xyz,spec=fea.prepare(mesh,h,side)
  _,_,_,f0,fr0,xyz0,spec0=fea.prepare(ref,h,side)
  fixed=np.ones(len(f0),bool);fixed[fr0]=False
  ix=np.flatnonzero(np.any(f0,axis=1)|fixed)
  err,i=cKDTree(xyz).query(xyz0[ix//3]);assert err.max()<1e-6
  dst=3*i+ix%3
  load=np.zeros_like(f);load[dst]=f0[ix]
  fr=np.ones(len(f),bool);fr[dst[fixed[ix]]]=False
  spec['original_load']=spec0['load_nodes'];spec['original_clamp']=spec0['clamp_nodes']
  return pts,ids,ke,load,np.flatnonzero(fr),xyz,spec
 class S(simp.System):pass
 dd=textwrap.dedent(inspect.getsource(simp.System.__init__)).replace("base=tm.load(P/f'P6C/P6/simulation/assets/head_{side}.stl')","base=stock").replace("prepare(base,1.,side)","prepare(base,step,side)").split("np.testing.assert_allclose")[0]
 ns=dict(vars(simp),prepare=prepared,stock=m,step=dx);exec(dd,ns);S.__init__=ns['__init__'];sy=S(s)
 baseline=json.loads((H/f'v59_73/stiff_{s}_{dx}.json').read_text())
 C=np.array(list(baseline['compliance_mm_per_N'].values()))
 ratio=C/sy.ref
 print('RESULT',p.name,s,dx,ratio.round(4),flush=True)
 target.write_text(json.dumps(dict(p6g=C.tolist(),q=sy.ref.tolist(),ratio=ratio.tolist(),spec=sy.spec,dx=dx),indent=1))
def sliceall(paths):
 sys.path.insert(0,str(P/'alltop'))
 import slicecheck
 slicecheck.H=D
 def one(v):
  p,s=v;f=p/f'head_{s}.stl';target=p/f'slice{s}.json'
  if target.exists():return
  r=slicecheck.data(f);target.write_text(json.dumps(r,indent=1))
 with ThreadPoolExecutor(2)as pool:list(pool.map(one,[(p,s)for p in paths for s in 'LR']))
if __name__=='__main__':
 s=sys.argv[1];paths=[D/('trial'+j) for j in sys.argv[2:]]
 if s=='slice':sliceall(paths)
 else:
  for dx in (1.,.8):
   for p in paths:bench(p,s,dx)
