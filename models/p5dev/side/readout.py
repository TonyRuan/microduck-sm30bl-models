from pathlib import Path
import json,numpy as np
from shutil import copy2
R=Path('v5/results');out=Path('deliver/side_checks')
m=json.loads((R/'nominal.json').read_text());z=json.loads((R/'random.json').read_text())
assert len(m['records'])==6 and len(z['records'])==48
for f in R.glob('*.json'):copy2(f,out/f.name)
def pitch(q):
 return np.degrees(-np.arctan2(q[0],q[2]))
names=['左侧 90°','右侧 90°','向左 47°，被动','向左 47°，预动作','向右 47°，被动','向右 47°，预动作']
table=[]
for i,r in enumerate(m['records']):
 b=r['pre'];a=r['transfer'];name=names[i]
 table.append(f"| {name} | {b['force_5ms_N']:.1f} | {a['force_5ms_N']:.1f} | {a['ms']/1000:.2f} | {pitch(r['up_end']):.2f}° | {r['cad_pre']} / {r['cad_transfer']} | {b['max_excess_deg']:.3f} / {a['max_excess_deg']:.3f} |")
print('\n'.join(table));print('max norm',max(r['qvel_end_norm']for r in m['records']));print('limits',[r['transfer']['limit_ms']for r in m['records']])
u=z['records'];print('random',sum(r['done']for r in u),'collision',sum(r['cad_pre']>0 for r in u),sum(r['cad_transfer']>0 for r in u),'retries',sum(r['retry_count']for r in u))
for b in ('pre','transfer'):
 for k in ('max_speed_rad_s','max_driving_rad_s','force_1ms_N','force_5ms_N','max_excess_deg'):
  v=np.array([r[b][k]for r in u]);print(k,round(v.min(),4),round(v.max(),4),int((v>.2).sum()),u[v.argmax()][b]['excess_joint'])
print('pitches',np.round([min(pitch(r['up_end'])for r in u),max(pitch(r['up_end'])for r in u)],2))
