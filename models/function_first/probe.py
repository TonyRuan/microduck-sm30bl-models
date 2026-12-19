from validate import *
g,o=models()
r=lambda q: np.radians(np.r_[[0,0,-10,-20,4],q,[0,0,10,20,-4]])
def test(q):
 a=g.contacts(r(q))
 if not a:return 0
 if o.contacts(r(q)):return 1
 return 2
for h in ('g','o'):
 ob=locals()[h]
 keep=(ob.node>=6)&(ob.node<=10)
 ob.pairs=ob.pairs[keep[ob.pairs].any(axis=1)]
import collections
a=json.loads((P/'tests/reach.json').read_text())['grids'][0]['extra']
print(a)
all_hits=collections.Counter()
for h,b in a:
 hits=g.contacts(r([-10,h,0,0,b]))
 all_hits.update(hits)
print(all_hits)
