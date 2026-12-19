from pathlib import Path
import json
D=Path(__file__).resolve().parent
def read(name):return json.loads((D/(name+'.json')).read_text())
sweep={}
for piece in ['F03_drive_cheek','rear_plugs','REF_SM30BL_case','F01_fixed_saddle']:
 data=read(piece)
 for s,p in data.items():
  sweep[s]={k:dict(samples=p[k]['n'],min_grid_mm=p[k]['nearest_mm'],lower_bound_mm=p[k]['continuous_lower_mm'])for k in ['at_5','at_6']}
D0=read('interval');assert all(not a['failed']and a['low_mm']>=.805 for a in D0.values())
common=dict(parts=len(D0),evaluations=sum(p['samples']for p in D0.values()),min_lower_bound_mm=min(p['low_mm']for p in D0.values()),min_sample_mm=min(p['witness_mm']for p in D0.values()))
x=read('interface');pn=x['ports'];assert len(pn)==12
old=x['old_sample'][1]['comparison']['old']['matches'];new=x['old_sample'][1]['comparison']['new']['near_mm']
stiff={}
for f in D.glob('stiffness_*.json'):
 p=read(f.stem)
 stiff[f.stem.split('_')[1]]=dict(old_deflection_mm=abs(p['old']['deflection_10N_vertical'][2]),new_deflection_mm=abs(p['new']['deflection_10N_vertical'][2]),worst_ratio=min(p['retention_general']))
a=dict(trunk=read('trunk'),interfaces=dict(lands=len(pn),max_bolt_loss_mm3=max(k['loss_mm3']for k in pn),max_entrance_mm3=max(k['entry_obstruction_mm3']for k in pn)),right_old_F03_hits=old,right_new_F03_clearance_mm=new,window_deg=dict(yaw=[-6,6],roll=[-11,11]),both_sides=common,stiffness=stiff,sweep=sweep)
(D/'summary.json').write_text(json.dumps(a,indent=2)+'\n')
print(common,stiff)
