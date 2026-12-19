from pathlib import Path
import sys,json,numpy as np,trimesh as tm
p=Path(__file__).resolve().parent
sys.path.insert(0,str(p.parents[1]/'gear'))
from train import trans,off
base=json.loads((p/'support.json').read_text())
gear=tm.load_mesh(p.parents[1]/'gear/cad/BC.stl')
results=[]
for a in base['poses']:
 n=a['neck_deg']
 if n not in (5,0,-5,-10,-12,-15,-20):continue
 T=trans('BC',np.radians(n))
 pts=(gear.vertices-off)@T[:3,:3].T+T[:3,3]+off
 gap=np.dot(a['n'],a['contact_mm'][0])-max(pts@a['n'])
 results.append(dict(n=n,contact=a['contacts'],paired=a['split'][0]['min_peak_nm'] is not None,real_BC_gap_mm=gap,conservative_ring_gap_mm=a['clearance_mm']['BC']))
 print(n,a['contacts'],gap)
(p/'gear_gap.json').write_text(json.dumps(results,indent=2))
