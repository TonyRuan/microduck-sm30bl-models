import sys
from pathlib import Path
D=Path(__file__).resolve().parent
P4=D.parents[1]/'p4dev/MicroDuck_SM30BL_P4'
sys.path.insert(0,str(P4/'geom'))
from cadcheck import *
g=Guard(P4/'simulation/balance.xml')
if len(sys.argv)>1:
 for path in map(Path,sys.argv[1:]):
  q=load(path);r=g.audit(q[::int(__import__('os').environ.get("STRIDE",5))]);dump(path.with_suffix('.cad.json'),r)
  print(path.stem,r['count'],r['clashes'],list(r['hits'])[:6],r['outside_xml'],r['min_ground_mm'])
else:
 for k in [-84,-44,-12,12,45]:
  for a in [-53,-17,12,53,74]:
   values=[]
   for p in range(-53,87,3):
    x=np.zeros(15);x[2:5]=[p,k,a];x[12:15]=-x[2:5]
    h=g.contacts(np.radians(x))
    if h:values.append((p,h[0]))
   if values:print(k,a,values[0],values[-1],flush=True)
