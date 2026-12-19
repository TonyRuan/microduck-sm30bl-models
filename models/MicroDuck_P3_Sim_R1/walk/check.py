"""Audit the delivered actor, run a direct reset/act replay, and verify test isolation."""
from hashlib import sha256
from pathlib import Path
import json
import numpy as np
import mujoco as mj
from policy import Walk,S,D,ACT,OBS

def read(p):return json.loads(p.read_text())
def digest(p):return sha256(p.read_bytes()).hexdigest()
def replay(name,zero,settle):
    m=mj.MjModel.from_xml_path(str(S/'balance.xml'))
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
    if settle:mj.mj_step(m,d,nstep=1500)
    c=Walk(m,zero=zero)
    q=d.qpos.copy();u=d.ctrl.copy()
    c.reset(d)
    np.testing.assert_array_equal(d.qpos,q)
    np.testing.assert_array_equal(d.ctrl,u)
    expected=np.load(D/'trajectories'/f'{name}.npz')
    angles=expected['angles'];tau=expected['torque'];cmd=expected['ctrl'];qpos=expected['qpos']
    assert len(angles)==len(tau)==20*len(cmd) and len(qpos)==len(cmd)+1
    bounds=read(S/'bounds.json')
    lo,hi=np.deg2rad([bounds[m.actuator(i).name] for i in range(m.nu)]).T
    assert not np.any((angles>hi)|(angles<lo))
    assert not np.any(abs(tau)>m.actuator_forcerange[:,1]+1.e-9)
    max_cmd=max_q=max_rate=0.
    for k in range(len(cmd)):
        ctrl=c.act(d)
        max_cmd=max(max_cmd,float(abs(ctrl-cmd[k]).max()))
        max_rate=max(max_rate,float(np.max(abs(d.ctrl-ctrl))/.02))
        assert np.isfinite(ctrl).all()
        d.ctrl[:]=ctrl;mj.mj_step(m,d,nstep=20)
        max_q=max(max_q,float(abs(d.qpos-qpos[k+1]).max()))
    assert max_q<1.e-6 and max_cmd<1.e-6 and max_rate<np.deg2rad(120)+1.e-9
    assert not d.warning.number.any()
    return dict(controller_frames=len(cmd),physics_steps=len(angles),max_qpos_diff=max_q,
                max_target_diff_rad=max_cmd,max_setpoint_rate_deg_s=float(np.rad2deg(max_rate)))
def audit():
    select=read(D/'selection.json')
    assert digest(D/'weights.npz')==select['weight_hash']==digest(D/'training'/f"actor_{select['checkpoint']:03d}.npz")
    assert digest(S/'balance.xml')==select['model_hash']
    assert digest(S/'tuned.json')==select['reference_hash']
    assert digest(S/'feedback.py')==select['control_hash']
    weights=np.load(D/'weights.npz')
    assert weights['w1'].shape==(24,OBS) and weights['w2'].shape==(ACT,24)
    assert all(np.isfinite(a).all() for a in weights.values())
    logs=[json.loads(l) for l in (D/'training'/'progress.jsonl').read_text().splitlines()]
    selected=int(weights['update'])
    assert logs[selected-1]['frames']==int(weights['frames'])
    assert logs[selected-1]['parameter_l2']>0
    names=['held','hard']
    seeds={'training':set(range(10000*int(weights['seed']),10000*int(weights['seed'])+6*len(logs))),
           'validation':{x['seed']for x in read(D/'validation.json')['configs']}}
    for name in names:
        a,b=[read(D/f'{name}_{k}.json') for k in ('zero','ppo')]
        assert a['hash']==b['hash']==select['weight_hash']
        assert a['configs']==b['configs']
        seeds[name]={x['seed']for x in a['configs']}
        assert len(a['runs'])==len(b['runs'])==len(seeds[name])
        for u,v,w in zip(a['runs'],b['runs'],a['configs']):
            assert u['seed']==v['seed']==w['seed']
            assert u['mass_kg']==v['mass_kg']
            assert max(u['max_step_deg'],v['max_step_deg'])<2.400001
    assert len(set.union(*seeds.values()))==sum(len(g) for g in seeds.values())
    audit=dict(mujoco=mj.__version__,numpy=np.__version__,selected_checkpoint=selected,
        selected_control_frames=int(weights['frames']),selected_ppo_decisions=sum(z['policy_decisions'] for z in logs[:selected]),
        total_ppo_decisions=sum(z['policy_decisions'] for z in logs),total_updates=len(logs),
        total_control_frames=logs[-1]['frames'],selected_actor_l2_change=logs[selected-1]['parameter_l2'],
        disjoint_seed_counts={k:len(t)for k,t in seeds.items()},replay={},hashes=select)
    for name in ['nominal','zero','takeover']:
        audit['replay'][name]=replay(name,name=='zero',name=='takeover')
    print(json.dumps(audit,indent=2))
    (D/'verification.json').write_text(json.dumps(audit,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':audit()
