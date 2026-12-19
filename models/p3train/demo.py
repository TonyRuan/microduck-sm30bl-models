"""Recompute all integrated demos, with a free body throughout each simulation."""
from skills import *
from geom.floor import model
from recovery.basics import setup, save
R=D/'runs';R.mkdir(exist_ok=True)
def episode(key,m,initial,n,requests,ppo=False,kick=None):
    d=setup(m,initial);bot=Duck(m,ppo);bot.reset(d)
    q=[];com=[];v=[];goals=[];modes=[];loads=[];torque=[]
    for j in range(n):
        if kick and j==kick[0]:d.qvel[0]+=kick[1]
        goal=bot.act(d,requests.get(j));modes.append(bot.mode)
        d.ctrl[:]=goal
        for _ in range(20):
            mj.mj_step(m,d)
            q.append(d.qpos.copy());v.append(d.qvel.copy());com.append(d.subtree_com[1].copy())
            torque.append(d.actuator_force.copy());loads.append(float(d.qfrc_constraint[2]))
        goals.append(goal)
    q=np.array(q);goals=np.array(goals);com=np.array(com)
    a=dict(name=key,initial=initial,ppo=ppo,frames=n,commands=requests,impulse_velocity=kick,events=bot.events,end=bot.mode,
           down=bot.down,height=q[-1,2],dx=com[-1,0]-com[0,0],hop_skipped=bot.hop.skipped,
           slew_deg_s=abs(np.diff(goals,axis=0)).max()/DEG*50,peak_5ms_N=np.convolve(loads,np.full(5,.2),'valid').max(),
           sat_ms=int(np.sum((abs(np.asarray(torque))>.980664).any(axis=1))))
    print(key,a['events'],round(a['dx'],3),round(a['height'],3),a['down'],a['hop_skipped'],flush=True)
    np.savez_compressed(R/(key+'.npz'),qpos=q,vel=v,com=com,ctrl=goals,torque=torque,load=loads,mode=modes)
    return a
if __name__=='__main__':
    m=model(head_guard=True)
    out=[episode('sequence'+('_ppo' if p else ''),m,'stand',650,{30:'walk',280:'hop',530:'walk',620:'stand'},p) for p in (False,True)]
    out+=[episode(k,m,k,155,{})for k in ('ff','fb','fl','fr')]
    out+=[episode('balance',m,'stand',305,{128:'walk',268:'stand'},False,(35,-.222))]
    out+=[episode('trip',m,'stand',310,{25:'walk',246:'hop'},False,(160,.68))]
    save(R/'episodes.json',out)
