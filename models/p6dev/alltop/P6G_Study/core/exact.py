import extract
from tune import *
from report import hardware
from keel import keel
old=extract.full
o=solid(orig(k))
v=keel(o,simplify=False)
print(v.status(),v.volume(),flush=True)
extract.full=lambda k:v
for tag in (90,94):
 r=emit(k,.32,levels=sets[tag],tag=tag+5)
 if r:
  b=solid(tm.load(f'trials/trunk_{tag+5}/cad.stl'))
  print(tag,[round((o^p).volume()-(b^p).volume(),7)for p,e in hardware(k)],flush=True)
