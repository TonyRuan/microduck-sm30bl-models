"""Fast simulation-only check with no file writes or serial communication."""
from skills import *
from geom.floor import model
from recovery.basics import setup
import hashlib
def verify():
 if (D/'SHA256SUMS').exists():
  for row in (D/'SHA256SUMS').read_text().splitlines():
   sha,p=row.split('  ',1)
   if hashlib.sha256((D/p).read_bytes()).hexdigest()!=sha:raise RuntimeError('Changed file: '+p)
  print('File checksums verified.')
 m=model(head_guard=True)
 for k in ['sequence','sequence_ppo','balance','trip','ff','fb','fl','fr']:
  cfg=next(e for e in json.loads((D/'runs/episodes.json').read_text()) if e['name']==k)
  d=setup(m,cfg['initial']);bot=Duck(m,cfg['ppo']);bot.reset(d)
  with np.load(D/'runs'/(k+'.npz')) as f:pose=f['qpos'][19::20];goals=f['ctrl']
  err=[];dy=[];max_rate=0
  for i in range(cfg['frames']):
   kick=cfg['impulse_velocity']
   if kick and i==kick[0]:d.qvel[0]+=kick[1]
   u=bot.act(d,cfg['commands'].get(str(i)))
   max_rate=max(max_rate,np.max(abs(u-d.ctrl))*50/DEG)
   if not (np.isfinite(u).all() and max_rate<120.000001):raise ValueError(k+' command')
   d.ctrl[:]=u;mj.mj_step(m,d,nstep=20)
   err.append(np.max(np.abs(u-goals[i])));dy.append(np.max(np.abs(d.qpos-pose[i])))
  if k in ('ff','fb','fl','fr','trip'):
   if bot.mode!='down' or bot.down is None or any(evt[1]=='hop'for evt in bot.events):raise ValueError(k+' did not lock')
  elif d.qpos[2]<.185 or (k.startswith('sequence') and (bot.hop.skipped or not any(ev[1]=='hop' for ev in bot.events))):raise ValueError(k+' lost stance')
  print(k,bot.mode,bot.down or '-',f'max abs difference commands {max(err):.4g}, qpos {max(dy):.4g}')
 print('Simulation checks complete. Auto-rise disabled. No hardware interface.')
if __name__=='__main__':verify()
