from headstock import *
from benchhead import bench
import gc
def check(s,tags):
 for dx in [1.,.8]:
  for t in tags:
   p=U/f't{t}';f=p/'cad'/f'head_{s}.stl'
   if not f.exists():continue
   try:
    bench(p,s,dx)
    read=lambda a:json.loads(a.read_text())
    r=read(p/f'test{s}_{dx}.json')
    base=read(SA/f'baseline/test{s}_{dx}.json')
    ratio=np.array(base['q'])/r['q']
    print('compare',s,t,dx,np.round(ratio,3),flush=True)
   except Exception as exc:print('error',s,t,repr(exc),flush=True)
   gc.collect()
if __name__=='__main__':check(sys.argv[1],sys.argv[2:])
