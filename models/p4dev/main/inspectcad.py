from pathlib import Path
import sys,time
K=Path(__file__).resolve().parents[1]/'MicroDuck_SM30BL_P4'
sys.path.insert(0,str(K/'geom'))
from cadcheck import *
g=Guard(K/'simulation'/(sys.argv[1]+'.xml'),groups=False)
print('parts',g.n,g.cache,flush=True)
for path in map(Path,sys.argv[3:]):
 stride=int(sys.argv[2]);st=time.time();q=load(path)
 d=g.audit(q[::stride]);d.update(stride=stride,sha256=sha(path),parts=g.n)
 print(path.stem,stride,d['count'],d['clashes'],list(d['hits'])[:10],d['outside_xml'],d['min_ground_mm'],round(time.time()-st,2),flush=True)
 dump(K/'checks'/('cad_'+path.stem+('_full' if stride==1 else '')+'.json'),d)
