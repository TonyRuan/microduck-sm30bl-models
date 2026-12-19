"""Train a Gaussian clipped-surrogate PPO with two on-policy MuJoCo collectors."""
import argparse,json,os,time,multiprocessing as mp
from pathlib import Path
import numpy as np
from policy import OBS,ACT,mean,D
from plant import Plant,domain

def init():
    global env
    env=Plant()

def sample(args):
    net,std,seed,level,n=args
    rows=[];stats=[]
    for ep in range(3):
        rng=np.random.default_rng(seed+ep+1234567)
        cfg=domain(seed+ep,level,nominal=rng.random()<.12)
        obs=env.reset(cfg);reward=0.
        for t in range(n):
            mu=mean(net,obs)
            action=(mu+std*rng.standard_normal(ACT)).astype(np.float32)
            r,done=env.segment(action)
            rows.append((obs,mu,action,r,done,t==n-1 or done,obs if done else env.obs))
            reward+=r
            if done:break
            obs=env.obs
        dx,dy,_=env.d.subtree_com[1]-env.start
        stats.append((env.t,not done,dx,abs(dy),reward))
    return np.stack([np.concatenate((a,b,c,[r,d,e],s)) for a,b,c,r,d,e,s in rows]),stats

def main():
    import torch
    from torch import nn
    torch.set_num_threads(1);torch.set_num_interop_threads(1)
    ap=argparse.ArgumentParser()
    ap.add_argument('--seed',type=int,default=211)
    ap.add_argument('--updates',type=int,default=180)
    ap.add_argument('--run',default='training')
    args=ap.parse_args()
    root=D/args.run;root.mkdir(exist_ok=True)
    torch.manual_seed(args.seed)
    actor=nn.Sequential(nn.Linear(OBS,24),nn.Tanh(),nn.Linear(24,ACT))
    value=nn.Sequential(nn.Linear(OBS,48),nn.Tanh(),nn.Linear(48,48),nn.Tanh(),nn.Linear(48,1))
    nn.init.orthogonal_(actor[0].weight,gain=.9)
    nn.init.zeros_(actor[0].bias)
    nn.init.orthogonal_(actor[2].weight,gain=.015)
    nn.init.zeros_(actor[2].bias)
    pa=torch.optim.Adam(actor.parameters(),lr=.0022,eps=1.e-5)
    pv=torch.optim.Adam(value.parameters(),lr=.004,eps=1.e-5)
    def weights():
        return tuple(x.detach().numpy().copy()for x in actor.parameters())
    def checkpoint(update):
        a=weights()
        np.savez(root/f'actor_{update:03d}.npz',w1=a[0],b1=a[1],w2=a[2],b2=a[3],
                 update=update,frames=frames,seed=args.seed)
    initial=weights();frames=0;checkpoint(0)
    t0=time.monotonic()
    with mp.get_context('spawn').Pool(2,initializer=init) as pool, (root/'progress.jsonl').open('w') as out:
        for k in range(args.updates):
            # Scheduled exploration, held fixed during each PPO update.
            frac=min(1.,k/(args.updates*.83))
            sigma=np.array([.40,.30],dtype=np.float32)*(1.-.52*frac)
            level=min(1.,.48+k/75.)
            n=58 if k<45 else 75 if k<115 else 92
            for pg in pa.param_groups:pg['lr']=.0022*(1.-.83*frac)
            net=weights()
            results=pool.map(sample,[(net,sigma,args.seed*10000+6*k+3*i,level,n)for i in range(2)])
            data=np.concatenate([x for x,s in results],axis=0)
            stats=np.vstack([s for x,s in results])
            frames+=int(stats[:,0].sum())
            x,oldmu,a,reward,done,cut,endobs=torch.split(torch.tensor(data,dtype=torch.float32),[OBS,ACT,ACT,1,1,1,OBS],dim=1)
            sd=torch.from_numpy(sigma)
            with torch.no_grad():
                oldlp=(-.5*((a-oldmu)/sd)**2).sum(axis=-1)
                base=value(x)
                delta=(reward+.975*(1-done)*value(endobs)-base).numpy().ravel()
                mask=cut.numpy().ravel();ga=0.;adv=np.empty_like(delta)
                for j in reversed(range(len(delta))):
                    ga=delta[j]+.975*.935*(1.-mask[j])*ga
                    adv[j]=ga
                targets=torch.from_numpy(adv)+base.flatten()
                advantage=torch.from_numpy((adv-adv.mean())/(adv.std()+1.e-6))
            epochs=0
            for epoch in range(5):
                for idx in torch.randperm(len(x)).split(96):
                    newmu=actor(x[idx])
                    newlp=(-.5*((a[idx]-newmu)/sd)**2).sum(axis=-1)
                    ratio=torch.exp(newlp-oldlp[idx])
                    unclipped=ratio*advantage[idx]
                    clipped=ratio.clamp(.82,1.18)*advantage[idx]
                    ploss=-torch.minimum(unclipped,clipped).mean()
                    pa.zero_grad();ploss.backward()
                    nn.utils.clip_grad_norm_(actor.parameters(),.5);pa.step()
                    vloss=(value(x[idx]).flatten()-targets[idx]).square().mean()
                    pv.zero_grad();vloss.backward()
                    nn.utils.clip_grad_norm_(value.parameters(),1.);pv.step()
                epochs+=1
                with torch.no_grad():
                    kl=.5*(((actor(x)-oldmu)/sd)**2).sum(dim=1).mean().item()
                if kl>.023:break
            assert np.isfinite(kl)
            dist=float(sum(np.square(u-v).sum()for u,v in zip(initial,weights()))**.5)
            log=dict(update=k+1,frames=frames,policy_decisions=len(x),level=level,sigma=sigma.tolist(),kl=kl,
                 epochs=epochs,parameter_l2=dist,value_loss=vloss.item(),policy_loss=ploss.item(),episode_s=n*.1,
                 success=stats[:,1].mean(),dx=stats[:,2].mean(),dy_abs=stats[:,3].mean(),reward=stats[:,4].mean(),elapsed=time.monotonic()-t0)
            print(json.dumps(log),file=out,flush=True)
            if (k+1)%5==0 or k+1==args.updates:
                checkpoint(k+1)
                print(k+1,frames,round(log['elapsed'],1),round(dist,3),np.round(stats.mean(axis=0),3),flush=True)
    torch.save(dict(actor=actor.state_dict(),critic=value.state_dict(),frames=frames,seed=args.seed,updates=args.updates),root/'last.pt')
if __name__=='__main__':main()
