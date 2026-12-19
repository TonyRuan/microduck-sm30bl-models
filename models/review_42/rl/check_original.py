"""Audit archived walking states, kinematics, solver sample alignment and lost initial velocity."""
import json
from pathlib import Path
import sys
import tempfile
import numpy as np
import mujoco as mj

ROOT = Path(__file__).resolve().parent
SCENE = ROOT.parents[1]/'compact_small'/'walking'
sys.path.insert(0, str(SCENE))
from control.rl.env import MicroDuckWalkEnv
from verify_walk import swing_events
from stable_baselines3 import PPO

env=MicroDuckWalkEnv(seconds=20,randomize=False)
m=env.model
torso=env.torso
g=json.loads((SCENE/'cad_guard/geometry.json').read_text())
meta=json.loads((SCENE/'model/parameters.json').read_text())
d=mj.MjData(m);mj.mj_resetData(m,d);mj.mj_forward(m,d)
joints=m.actuator_trnid[:,0]
act_names=[m.joint(int(j)).name for j in joints]
assert len(set(act_names))==15 and act_names==list(g['joints'])
axes=np.asarray([g['joints'][name]['axis'] for name in act_names])
centers=np.asarray([g['joints'][name]['center'] for name in act_names])
span=np.asarray([meta['joints'][name]['joint_range_deg'] for name in act_names])
checks=dict(axis_component_error=float(np.max(abs(d.xaxis[joints]-axes))),
            anchor_mm_error=float(np.max(abs(d.xanchor[joints]*1000-centers))),
            range_deg_error=float(np.max(abs(np.degrees(m.jnt_range[joints])-span))),
            force_cap_error_Nm=float(np.max(abs(np.abs(m.actuator_forcerange)-.980665))),
            one_free_base=bool(m.nq==22 and m.nv==21 and m.jnt_type[0]==mj.mjtJoint.mjJNT_FREE),
            no_mocap_or_constraints=bool(m.nmocap==0 and m.neq==0))
out=dict(mujoco=mj.__version__,configuration=checks)
for name in ['walk','ppo']:
    with np.load(SCENE/'results'/(name+'.npz')) as trace:
        h={n:trace[n] for n in trace.files}
    ev=swing_events(h['t'],h['sole'],h['clear'],h['loads'])
    steps=[e for e in ev if e['foot_swing_dx_mm']>1]
    q=h['qpos'][:,m.jnt_qposadr[joints]]
    low,high=m.jnt_range[joints].T
    overshoot=np.maximum(0,np.maximum(low-q,q-high))
    per_axis=np.degrees(np.max(overshoot,axis=0))
    f=h['loads']; torque=h['torque_Nm'];speed=h['qvel'][:,m.jnt_dofadr[joints]]
    motor=torque*speed>0
    max_i=np.unravel_index(np.argmax(abs(speed)),speed.shape)
    row=dict(samples=len(q),duration_s=float(h['t'][-1]),forward_com_m=float(h['com'][-1,0]-h['com'][0,0]),
             forward_steps=len(steps),all_swings=len(ev),
             min_swing_advance_mm=min(e['foot_swing_dx_mm'] for e in ev),
             alternations=sum(x['side']!=y['side'] for x,y in zip(steps,steps[1:])),
             over_limit_deg={n:float(v) for n,v in zip(act_names,per_axis) if v>1e-8},
             peak_vertical_force_per_foot_N=f.max(axis=0).tolist(),max_combined_force_N=float(np.max(f.sum(axis=1))),
             p99_vertical_force_N=float(np.percentile(f,99)),max_torque_Nm=float(np.max(np.abs(torque))),
             max_speed_rad_s=float(np.max(abs(speed))),max_motoring_speed_rad_s=float(np.max(abs(speed[motor]))),
             peak_omega_axis=act_names[max_i[1]],peak_omega_s=float(h['t'][max_i[0]]),
             peak_omega_power_W=float(speed[max_i]*torque[max_i]))
    out[name]=row
    print(name,row)
    if name!='ppo':continue
    policy=PPO.load(SCENE/'control/rl/pretrained/policy.zip',device='cpu')
    obs,_=env.reset(seed=81); qstates=[]; forces=[]; gaps=[]; times=[]
    for k in range(1000):
        obs,r,te,tr,info=env.step(policy.predict(obs,deterministic=True)[0])
        qstates.append(env.data.qpos.copy());forces.append(info['loads_n']);gaps.append(info['clearance_m']);times.append(info['time_s'])
        if te or tr: break
    idx=np.rint(np.array(times)/m.opt.timestep).astype(int)
    load_deviation=np.array(forces)-h['loads'][idx]
    out['legacy_timing']=dict(ticks=len(times),qpos_error=float(np.max(abs(qstates-h['qpos'][idx]))),
             clearance_error_same_t_mm=float(np.max(abs(gaps-h['clear'][idx]))*1000),
             clearance_error_one_ms_earlier_mm=float(np.max(abs(gaps-h['clear'][idx-1]))*1000),
             max_abs_load_error_N=float(np.max(abs(load_deviation))),
             false_support_count_gt_1N=int(np.sum((np.array(forces)>1)!=(h['loads'][idx]>1))))
    print(out['legacy_timing'])
env.close()
(ROOT/'results/original.json').write_text(json.dumps(out,indent=2)+'\n')
