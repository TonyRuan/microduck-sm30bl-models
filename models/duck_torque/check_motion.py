"""Check guard pairs on the true integrated 1 ms trajectory (plus exact start)."""
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import hashlib,sys,json
import numpy as np
from stance.guard import CadGuard
D=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def scan(task):
    p,i,j,stock=task
    if stock:
        from cad_guard import CadGuard as Original
        g=Original()
    else:g=CadGuard()
    assert list(g.joint_names)==list(json.loads((D/'run/limits.json').read_text()))
    with np.load(p) as t:
        q=np.vstack([t['qpos'][0,7:],t['angles']])
        np.testing.assert_allclose(q[::20],t['qpos'][:,7:],atol=1.e-10)
    hits=[]
    for n in range(i,j):
        h=g.contacts(q[n])
        if h:hits.append((n,h))
    return hits
if __name__=='__main__':
    path=Path(sys.argv[1]);workers=int(sys.argv[2]) if len(sys.argv)>2 else 6
    scene=json.loads(path.with_suffix('.json').read_text())['scene_sha256']
    stock=scene==sha(D/'run/original.xml')
    assert stock or scene==sha(D/'run/scene.xml')
    with np.load(path) as trace:n=len(trace['angles'])+1
    bounds=np.linspace(0,n,workers+1,dtype=int)
    with ProcessPoolExecutor(workers) as pool:
        hits=sum(pool.map(scan,[(path,int(i),int(j),stock) for i,j in zip(bounds,bounds[1:])]),[])
    data=dict(trace_sha256=sha(path),guard_sha256=sha(D.parent/'fit_42/training/cad_guard/__init__.py' if stock else D/'stance/guard.py'),samples=n,step_ms=1,hit_samples=len(hits),first=hits[:12])
    print(data)
    path.with_name(path.stem+'_cad.json').write_text(json.dumps(data,indent=2)+'\n')
