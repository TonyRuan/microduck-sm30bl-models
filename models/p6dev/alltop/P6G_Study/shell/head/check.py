from base import *
from screen import stiffness
import sys
def check(s,k,dx):
 m,X=layout(s);f=D/k/f'head_{s}.stl'
 if not f.is_file():return
 name=f.parent/f'stiff_{s}_{dx}.json'
 if name.exists() and name.stat().st_mtime>f.stat().st_mtime:return
 b=stiffness(tr.load(f).apply_transform(X),dx,s,'top')
 base=json.loads((P/f'light/struct/base_{s}_{dx}.json').read_text())
 assert b['load_nodes']==base['load_nodes'] and b['clamp_nodes']==base['clamp_nodes']
 r=b['relative_stiffness']={k:base['compliance_mm_per_N'][k]/y for k,y in b['compliance_mm_per_N'].items()}
 print('TEST',k,s,dx,np.array(list(r.values())).round(4),flush=True)
 name.write_text(json.dumps(b,indent=1))
if __name__=='__main__':
 for k in sys.argv[2:]:
  for s in 'LR':check(s,k,float(sys.argv[1]))
