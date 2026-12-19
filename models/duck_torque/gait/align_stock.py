"""Only adjust the common knee trim on the unthinned 3.518 kg mechanical build."""
from pathlib import Path
import sys, tempfile, json
from concurrent.futures import ProcessPoolExecutor
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent/'run'))
from walk import PPO,read,save,evaluate
run=D.parent/'run'
def trial(k):
    p=read(run/'reference.json')
    p['parameters'][28]=k;p['source']='original_prints_knee_trim'
    with tempfile.TemporaryDirectory() as tmp:
        pfile=Path(tmp)/'p.json';save(pfile,p)
        r=evaluate(agent=PPO.load(run/'policy.zip',device='cpu'),scene=D/'stock10.xml',box=D/'stock10.json',parameters=pfile,seconds=20)
    print(k, r['seconds'],r['dx_m'],r['dy_m'],r['forward'],r['any_axis_hit_pct'],round(r['peak_yaw_deg'],2),flush=True)
    return dict(p=p,r=r)
if __name__=='__main__':
    with ProcessPoolExecutor(7) as pool:
        rows=list(pool.map(trial,[-.48,-.52,-.56,-.6,-.64,-.68,-.72,-.76,-.8,-.84,-.88,-.92,-.96,-1.]))
    save(run/'results/stock_align.json',rows)
    best=min(rows,key=lambda v:abs(v['r']['dy_m'])+max(0,20-v['r']['seconds'])+max(0,1.54-v['r']['dx_m'])+.001*v['r']['any_axis_hit_pct'])
    save(run/'stock.json',best['p'])
