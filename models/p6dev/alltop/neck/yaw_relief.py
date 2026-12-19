"""Preserve the original P6F nominal static gaps on two co-moving hardware bodies."""
from two import *
from extract import export
def run_relief():
 B=bodies();o=solid(loadpart(k));s=solid(stl_world(k,D/f'print/{k}.stl'))
 sol=s;target=path(k,'hardware')
 for label in [k1,k2]:
  ref=solid(B[label]);curr=ref^sol
  lo,hi=np.array(curr.bounding_box()).reshape(2,3)
  for w in [1.8,3.1,4.8,7.]:
   box=md.Manifold.cube(hi-lo+2*w).translate(lo-w)
   env=(ref^box).hull().minkowski_sum(md.Manifold.sphere(.54,32))
   cand=sol-env;print(label,w,'gap',cand.min_gap(ref,.9),'delta',(sol^env).volume(),flush=True)
   if cand.min_gap(ref,1.)>.42:break
  sol=cand
 assert ((s-sol)^guards(k)).volume()<1e-4
 u,e,lost=export(k,sol,target)
 u.vertices[:,2]-=float(u.bounds[0,2]);u.export(target)
 T=np.array(read(D/'summary.json')[k]['print_to_assembly'])
 m=solid(tm.load(target).apply_transform(T));res={'before':{},'after':{},'P6F':{}}
 for code,x in [('before',s),('after',m),('P6F',o)]:
  for label in [k1,k2]:
   ref=solid(B[label]);res[code][label]=dict(gap_mm=x.min_gap(ref,1.),overlap_mm3=(x^ref).volume())
 print(res,flush=True)
 res.update(sha256=sha(target),print_to_assembly=T,min_z_mm=u.bounds[0,2],removed_mm3=s.volume()-m.volume())
 res['checks']=run(k,['hardware'],grids[k])['hardware']
 save(D/'hardware.json',res)
if __name__=='__main__':run_relief()
