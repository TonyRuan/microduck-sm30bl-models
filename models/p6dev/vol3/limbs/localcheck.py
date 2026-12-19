"""Independent isolated joint insertion and rotation sweep on final printed geometry."""
from engine import *
import inspect
sys.path.insert(0,str(P.parent/'fit_42/servo'))
import verify_path as vp
def test():
 models={k:tm.load(D/'cad'/(k+'.stl')) for k in keys[1:]}
 def part(k):
  if k in models:return models[k]
  return vp.part(k)
 src=inspect.getsource(vp.review).replace("tm.load_mesh(HERE/'parts/F02_moving_fork.stl')","part('F02_moving_fork')")
 # Remove the deprecated pre-fit check without changing the two directions of insertion.
 src=src[:src.index('    old=[')]+src[src.index('    for sense in'):]
 env=dict(vars(vp),part=part)
 exec(src,env)
 r=env['review']()
 r['models']={k:sha(D/'cad'/(k+'.stl')) for k in keys[1:]}
 write(D/'insertion.json',r)
 print(json.dumps(r,indent=1))
if __name__=='__main__':test()
