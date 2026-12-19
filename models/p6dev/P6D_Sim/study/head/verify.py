from build import *
import sys
sys.path.insert(0,str(D.parent/'struct'))
from screen import stiffness
def verify(folder,s,dx):
 out=D/folder/f'metrics_{s}_{dx}.json'
 if out.exists():return json.loads(out.read_text())
 a,X=layout(s)
 m=tr.load_mesh(D/folder/f'head_{s}.stl').apply_transform(X)
 rec=stiffness(m,dx,s,folder)
 b=json.loads((D.parent/'struct'/f'base_{s}_{dx}.json').read_text())
 assert b['clamp_nodes']==rec['clamp_nodes'] and b['load_nodes']==rec['load_nodes']
 rec['relative_stiffness']={k:b['compliance_mm_per_N'][k]/c for k,c in rec['compliance_mm_per_N'].items()}
 print('REL',folder,s,dx,np.array(list(rec['relative_stiffness'].values())).round(3),flush=True)
 out.write_text(json.dumps(rec,indent=2))
 return rec
if __name__=='__main__':
 for folder in sys.argv[3:]:
  for s in sys.argv[1]:verify(folder,s,float(sys.argv[2]))
