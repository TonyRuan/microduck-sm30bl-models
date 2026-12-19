"""Read-only archive, kinematic, limit and trial consistency checks. Does not re-run planning."""
from pathlib import Path
import hashlib, json, numpy as np
D=Path(__file__).resolve().parent
V=D/'verified'
def read(f):return json.loads(f.read_text())
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def check():
 man=D/'SHA256SUMS'
 if man.exists():
  for row in man.read_text().splitlines():
   h,n=row.split('  ',1);assert sha(D/n)==h,n
 assert sha(D/'simulation/balance.xml')=='224364f4f088e4fbb669a7cd530452726d83d257e4e44d74111acf2d45ce2b20'
 sumry=read(V/'summary.json')
 for name,n in dict(main=68,main_expanded=68,online=24,calibrated=24,refine=24,unseen=16,moving=8,moving_expanded=8).items():
  assert sumry[name]['n']==n,name
 for name in ('online','calibrated','refine','unseen'):
  rows=read(V/(name+'.json'))
  assert sumry[name]==dict(n=len(rows),stand=sum(x['getup']for x in rows),within=sum(x['within'] for x in rows))
  for x in rows:
   if name in ('unseen','refine') and x['planner']:
    ticks=[w['i']for w in x['planner']['updates']]
    assert ticks==sorted(set(ticks))
 paths=sorted([*V.glob('*.npz'),*(D/'retry').glob('*.npz')])
 replay={x['name']:x for x in read(V/'replay.json')}
 assert len(paths)==len(replay)
 total=0
 for f in paths:
  j=read(f.with_suffix('.json'));cad=read(f.with_name(f.stem+'_cad.json'));r=replay[str(f.relative_to(D))]
  assert cad['sha256']==sha(f) and r['max_qpos_error_at_command_ticks']<1e-8
  with np.load(f,allow_pickle=False)as z:
   N=len(z['qpos']);total+=N
   assert r['steps']==N==len(z['ctrl'])*20==cad['count']
   assert np.max(np.abs(z['torque']))<=.980665*j.get('ratio',1)+1.e-8
   t=round((j.get('wait',2)+j['after'])*50)
   assert bool(z['ok'][t-50:t].all())==j['stable']
   assert j['getup']==(j['down']and j['stable'])
   assert bool(j['getup'] and j['rise']['max_deg']<=.01 and j['rise']['drive_speed']<73*np.pi/30+1e-6)==j['within']
 print('OK',len(paths),'recordings,',total,'physics steps')
if __name__=='__main__':check()
