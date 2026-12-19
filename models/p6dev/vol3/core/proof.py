"""Archive scalar trial records including rejected settings and check final file pairs."""
from optimize import *
from progress import choices
from surface import good
import shutil
out={}
for tag in sorted((here/'trial').glob('*')):
 if not (tag/'spec.json').is_file():continue
 q=read(tag/'spec.json')
 side=q['k'];pick=tag.name==side+'_%.4f'%choices[side]
 ratios=[read(f)['min_ratio'] for f in sorted(tag.glob('check*.json'))]
 out[tag.name]=dict(selected=pick,threshold=q['threshold'],volume=q['volume'],min_ratio=min(ratios,default=None),meshes=len(ratios),print_sha256=q['print_sha256'],cad_sha256=q['cad_sha256'])
 if pick:
  for sub in ['print','cad']:
   f=here/sub/(side+'.stl');assert good(tm.load(f)) and sha(f)==q[sub+'_sha256']
put(here/'data/variants.json',out)
s=read(here/'data/sweep.json')
assert not any(v['hits'] for v in s['items'].values())
for k in keys:assert sha(here/'cad'/(k+'.stl'))==s['sha'][k]
for sub in ['print','cad']:
 f=read(here/('data/sweep_'+sub+'.json'))
 assert max(f['entry'],f['ports_xor_mm3'])<.001
 assert all(a['hits']==0 and a['min_gap']>.5 for a in f['plugs'].values())
 for side in ['left','right']:
  for key in ['horn','cheek','fork']:
   r=f[side][key];assert r['hits']==0 and r['lower_bound']>.20
print('PASS',len(out),sum(x['selected']for x in out.values()),len(s['items']))
