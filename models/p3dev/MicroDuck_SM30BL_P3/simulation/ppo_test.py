"""Train a small residual PPO from scratch on this MJCF, then reload and evaluate."""
import json, numpy as np, torch
from stable_baselines3 import PPO
from duck_env import Duck,D
import gymnasium as gym
class Fine(gym.ActionWrapper):
    """Action ±1 corresponds to a ±0.20 degree residual."""
    def action(self, action):
        return np.asarray(action)*.10
def evaluate(net=None):
    env=Fine(Duck(duration=20.))
    obs,_=env.reset(seed=402)
    reward=0.; acts=[];sat=[]
    for i in range(1000):
        action=np.zeros(15,np.float32) if net is None else net.predict(obs,deterministic=True)[0]
        obs,r,done,trunc,info=env.step(action)
        assert np.isfinite(r) and np.isfinite(obs).all()
        reward+=r;acts.append(action);sat.append(info['leg_or_head_at_limit'])
        if done or trunc:break
    env.close()
    return dict(steps=i+1,terminated=bool(done),truncated=bool(trunc),dx_m=info['dx_m'],reward=reward,sat_percent=float(np.mean(sat)*100),residual_rms_deg=float(np.mean(np.square(acts))**.5*.20))
def main():
    torch.set_num_threads(1);torch.set_num_interop_threads(1)
    env=Fine(Duck(duration=6.))
    model=PPO('MlpPolicy',env,seed=205,device='cpu',n_steps=512,batch_size=64,n_epochs=4,learning_rate=1.5e-4,policy_kwargs=dict(net_arch=[64,64],log_std_init=-.7))
    start=torch.cat([p.flatten().detach().clone() for p in model.policy.parameters()])
    model.learn(total_timesteps=8192)
    end=torch.cat([p.flatten().detach() for p in model.policy.parameters()])
    delta=float(torch.linalg.norm(end-start))
    assert delta>0 and torch.isfinite(end).all()
    file=D/'p3_smoke.zip';model.save(file)
    report=dict(seed=205,training_frames=model.num_timesteps,updates=model._n_updates,l2_change=delta,reference=evaluate(),reloaded=evaluate(PPO.load(file,device='cpu')))
    print(report,flush=True)
    (D.parent/'checks/ppo.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    env.close()
if __name__=='__main__':main()
