"""Audit sampled motion against inter-link STL triangles, separately from ground clearance."""
from pathlib import Path
import numpy as np,sys,json,time,hashlib
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D/'geom'))
from cadcheck import Guard,sha,dump
def check(g,path):
 j=json.loads(path.with_suffix('.json').read_text())
 with np.load(path,allow_pickle=False)as a:q=a['qpos']
 r=g.audit(q);cut=int(round(1000*j.get('wait',2.)))
 hit=np.zeros(len(q),bool)
 for ks in r['hits'].values():hit[ks]=True
 r.update(sha256=sha(path),step_ms=1.0,fall_overlap=int(sum(hit[:cut])),recovery_overlap=int(sum(hit[cut:])),start_recovery_ms=cut)
 print(path.stem,len(q),r['clashes'],int(sum(hit[cut:])),list(r['hits'])[:2],flush=True)
 dump(path.with_name(path.stem+'_cad.json'),r)
if __name__=='__main__':
 g=Guard(D/'simulation/balance.xml')
 for fn in sys.argv[1:]:check(g,Path(fn))
