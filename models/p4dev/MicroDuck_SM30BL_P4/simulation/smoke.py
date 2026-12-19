from duck_env import *
import argparse
if __name__=='__main__':
 p=argparse.ArgumentParser()
 p.add_argument('--reload',action='store_true')
 args=p.parse_args()
 for case in ['stand','ff','fb','prone','back','fl','fr']:
  walk=case=='stand';task='walk' if walk else 'recover'
  env=DuckEnv(task,randomize=False,scenario=case)
  obs,info=env.reset(seed=12)
  z=np.load(OUT/'walk.npz' if walk else D.parent/'recovery/results'/(case+'.npz'))
  pos=z['qpos'][19::20];u=z['ctrl'] if walk else z['ctrl'][::20]
  if args.reload:
   from stable_baselines3 import PPO
   file=OUT/'learn'/(task+'.zip')
   a,_=PPO.load(file,device='cpu').predict(obs,deterministic=True)
   assert a.shape==(15,) and np.isfinite(a).all()
  first=None;maxerr=0
  for i in range(env.env_steps):
   obs,score,finish,end,extra=env.step(np.zeros(15))
   err=np.max(abs(pos[i]-env.d.qpos));ue=np.max(abs(u[i]-env.d.ctrl));maxerr=max(maxerr,err)
   if first is None and err>1.e-10:first=(i,err,ue)
   if finish or end:break
  print(case,i+1,first,maxerr,flush=True)
  assert maxerr<1.e-9
