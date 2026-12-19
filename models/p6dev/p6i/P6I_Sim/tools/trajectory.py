from pathlib import Path
import json,hashlib
H=Path(__file__).resolve().parent.parent
read=lambda p:json.loads(p.read_text())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
import numpy as np,csv,collections
stats=collections.defaultdict(lambda:[0]*9)
pairs=collections.defaultdict(list)
rec=[]
for suite in ['nominal','blind','range','derate','fine','sensitivity']:
 d=H/f'out/{suite}_new'
 for j in read(d/'summary.json'):
  k=int(round(j.get('ratio',1)*100)) if suite in ('fine','derate') else suite
  p=d/(j['tag']+'_cad.json');c=read(p);tr=d/(j['tag']+'.npz')
  assert c['count']==c['source_count']==18500 and c['stride']==1 and c['sha256']==sha(tr)
  ok=not(c['other_ms']or c['secondary_risk_ms']or c['confirmed_secondary_ms'])
  with np.load(tr) as z:
   angles=np.rad2deg(z['qpos'][:,[10,20]])*[1,-1]
  f01=[];thigh=[]
  for pair,ix in c['hits'].items():
   if not ix or 'shin'not in pair:continue
   side=int('right_shin'in pair)
   if 'F01_fixed_saddle' in pair:f01.extend(angles[ix,side].tolist())
   elif 'thigh' in pair:thigh.extend(angles[ix,side].tolist())
  if f01:pairs[k].append((j['tag'],min(f01),max(f01),len(f01)))
  stats[k]=list(map(sum,zip(stats[k],[1,j['getup'],ok,ok and j['getup'],j['within'],bool(f01),bool(thigh),int(angles.max()>50),int(angles.max()>51.5292518)])))
  rec.append(dict(suite=suite,tag=j['tag'],percent=round(j.get('ratio',1.)*100,4),getup=int(j['getup']),geometry=int(ok),both=int(ok and j['getup']),strict=int(j['within']),knees_L_max=angles[:,0].max(),knees_R_min=-angles[:,1].max(),outside_deg=max(c['over_limit_deg']),F01_LR_contact_ms_sum=len(f01),F01_first_angle_abs_deg=min(f01,default=''),thigh_LR_contact_ms_sum=len(thigh),worst_reaction_Nm=j['rise']['stop_Nm'],reaction_axis=j['rise']['stop_axis'],drive_rad_s=j['rise']['drive_speed'],ground_min_mm=c.get('min_ground_mm'),settled=round(2+j['settle'],3)if j['getup'] else None,sha256=c['sha256']))
print('count, stand, geometry, both, strict, F01, thigh, past50, past51.529')
for k,v in stats.items():
 print(k,v,min([b for a,b,c,d in pairs[k]],default=None),max([c for a,b,c,d in pairs[k]],default=None))
print('97%',pairs[97]);print('nominal:')
for v in rec[:8]: print(*[v[k]for k in ['tag','knees_L_max','knees_R_min','outside_deg','worst_reaction_Nm','reaction_axis','drive_rad_s','ground_min_mm','settled']])
assert len(rec)==192
with (H/'data/all192.csv').open('w',encoding='utf-8-sig',newline='')as f:
 w=csv.DictWriter(f,fieldnames=list(rec[0]));w.writeheader();w.writerows(rec)
