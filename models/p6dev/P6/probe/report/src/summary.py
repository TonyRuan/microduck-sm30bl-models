"""Combine the stop and opposing F02 compliances in series."""
import numpy as np, json,csv
from pathlib import Path
D=Path(__file__).resolve().parents[1]
def get(q):return json.loads((D/q).read_text())
def summarize():
 with (D/'loads.csv').open('w',newline='') as f:
  w=csv.writer(f);w.writerow(['part','dx_mm','patch','torque_Nm','force_N','avg_MPa','normal_mm','deg','K_Nm_per_rad','von_mises_p99_MPa','von_mises_peak_MPa','remaining_to_original_edge_deg'])
  for key in ['neck_front','left_thigh','right_thigh']:
   before,after=get(f'gaps/{key}_gap.json')['hit_old_new']
   for dx in [.65,.5,.4]:
    a,b=[get(f'fea/{k}_{dx}.json')for k in [key,'F02']]
    for j in [0,1]:
     p=a['result'][j];q=b['result'][j]
     for scale in (1.,2.):
      case=get('contact.json')[key]['cases'][j+(0 if scale==1. else 2)]
      torque=1.2*scale
      deg=(p['deg']+q['deg'])*scale
      move=(p['mean_normal_motion_mm']+q['mean_normal_motion_mm'])*scale
      stiff=torque/np.radians(deg)
      stress=np.maximum(p['vm_p95_p99_p999_max_MPa'],q['vm_p95_p99_p999_max_MPa'])*scale
      w.writerow([key,dx,p['patch'],torque,case['force_N'],case['mean_pressure_MPa'],move,deg,stiff,stress[1],stress[-1],after-before-deg])
      if key!='right_thigh': print(key,dx,p['patch'],torque,' '.join([f'{x:.4f}'for x in [move,deg,stiff,stress[1],stress[-1],after-before-deg]]))
if __name__=='__main__':summarize()
