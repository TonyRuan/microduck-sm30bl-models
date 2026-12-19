"""Summarize actual 1 ms output samples, including load peaks, time at cap and speed while powering."""
import numpy as np,json
from pathlib import Path
ROOT=Path(__file__).resolve().parent
def read(p):return json.loads(p.read_text())
cfg=read(ROOT/'model/parameters.json')
report=read(ROOT/'results/verified.json')
keys=cfg['joint_order']
a=np.load(ROOT/'results/verified.npz')
tau=a['torque_Nm'];v=a['qvel'][:,6:];pos=np.degrees(a['qpos'][:,7:]);dt=a['t'][1]-a['t'][0]
rows={}
box=read(ROOT/'model/walk_limits_deg.json')
for i,k in enumerate(keys):
    cap=cfg['joints'][k]['force_cap_Nm']
    mask=abs(tau[:,i])>=cap-1.e-6
    shifts=np.diff(np.r_[False,mask,False].astype(int))
    lengths=np.flatnonzero(shifts==-1)-np.flatnonzero(shifts==1)
    mot=v[:,i]*tau[:,i]>0
    lo,hi=box[k]
    rows[k]=dict(range_deg=[pos[:,i].min(),pos[:,i].max()],inside_envelope=bool(np.all((pos[:,i]>=lo)&(pos[:,i]<=hi))),
        RMS_Nm=float(np.sqrt(np.mean(tau[:,i]**2))),peak_Nm=abs(tau[:,i]).max(),at_cap_percent=100*mask.mean(),
        longest_at_cap_ms=1000*dt*lengths.max(initial=0),abs_peak_rad_s=abs(v[:,i]).max(),
        motoring_peak_rad_s=abs(v[mot,i]).max(initial=0))
ev=report['events'];foot=a['loads']
out=dict(axes=rows,total_samples=len(tau),p99_vertical_load_N=np.percentile(foot,99,axis=0).tolist(),peak_N=foot.max(axis=0).tolist(),
    forward_mm_min_median_max=np.percentile([i['foot_swing_dx_mm'] for i in ev],[0,50,100]).tolist(),
    ground_clearance_peak_mm_min_median_max=np.percentile([i['fully_clear_mm'] for i in ev],[0,50,100]).tolist(),
    ahead_at_landing_mm_min_median_max=np.percentile([i['leading_relative_other_at_landing_mm'] for i in ev],[0,50,100]).tolist())
(ROOT/'results/drive.json').write_text(json.dumps(out,indent=2)+'\n')
print({k:v for k,v in out.items() if k!='axes'})
print(rows['left_knee'],rows['right_knee'])
assert all(r['inside_envelope'] for r in rows.values())
