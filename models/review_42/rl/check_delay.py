"""Probe the baseline controller with pure command transport delay at fixed physical parameters.

These are hypothetical sensitivity cases, not measured communication latency.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import mujoco as mj

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'compact_small'/'walking'))
from learning.policy import WavePolicy
from verify_walk import sole_vertices, swing_events


def run(root, parameter_path, milliseconds, seconds):
    model=mj.MjModel.from_xml_path(str(root/'model/scene.xml'))
    d=mj.MjData(model)
    mj.mj_resetDataKeyframe(model,d,model.key('stand').id)
    mj.mj_forward(model,d)
    feedback=WavePolicy(model,parameter_path)
    feedback.reset(d)
    original=d.subtree_com[feedback.torso].copy()
    orientation=d.xmat[feedback.torso].reshape(3,3)[:,2].copy()
    bottom=[sole_vertices(model,side) for side in ('left','right')]
    floor=model.geom('ground').id
    ground_geoms={i:k for k,side in enumerate(('left','right')) for i in range(model.ngeom)
                  if (model.geom(i).name or '').startswith(side+'_sole_') or model.geom(i).name==side+'_foot_shell'}
    ids=[model.site(side+'_sole').id for side in ('left','right')]
    force=np.zeros(6)
    tick=feedback.physics_steps
    lag=round(milliseconds*.001/model.opt.timestep)
    steps=round(seconds/model.opt.timestep)
    commands=[d.ctrl.copy()]; recorded=[];max_tilt=0.
    for i in range(steps):
        if i%tick==0:
            # Policy slew is measured relative to its previous command, independently
            # of the actual command that is still held by the drive.
            d.ctrl[:]=commands[-1]
            commands.append(feedback.act(d).copy())
        d.ctrl[:]=commands[0 if i<lag else 1+(i-lag)//tick]
        mj.mj_step(model,d)
        if i%5!=0:continue
        tilt=np.degrees(np.arccos(np.clip(orientation@d.xmat[feedback.torso].reshape(3,3)[:,2],-1,1)))
        max_tilt=max(max_tilt,float(tilt));loads=np.zeros(2);other=0.
        for j,c in enumerate(d.contact):
            if floor not in c.geom:continue
            a,b=c.geom
            mj.mj_contactForce(model,d,j,force)
            side=ground_geoms.get(b if a==floor else a)
            if side is None:other+=force[0]
            else:loads[side]+=force[0]
        heights=[float(d.geom_xpos[g,2]+np.min(v@d.geom_xmat[g].reshape(3,3)[2])) for g,v in bottom]
        recorded.append((i*model.opt.timestep,d.site_xpos[ids].copy(), heights,loads))
        if tilt>40 or d.subtree_com[feedback.torso,2]<.13 or other>2:
            break
    t,pos,z,loads=[np.array(x) for x in zip(*recorded)]
    steps_found=[event for event in swing_events(t,pos,z,loads) if event['foot_swing_dx_mm']>1.]
    return dict(lag_ms=milliseconds,seconds=round(float(d.time),4),stance_completed=i==steps-1,
                com_delta_m=(d.subtree_com[feedback.torso]-original).tolist(),peak_tilt_deg=max_tilt,
                forward_landings=[sum(ev['side']==side for ev in steps_found) for side in ('left','right')],
                adjacent_alternations=sum(a['side']!=b['side'] for a,b in zip(steps_found,steps_found[1:])))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--walking',type=Path,default=HERE.parents[1]/'compact_small'/'walking')
    p.add_argument('--seconds',type=float,default=12.)
    args=p.parse_args()
    results={}
    for key in ('parameters','derating_parameters'):
        rows=[]
        for ms in (0,2,5,10,15,20,30):
            r=run(args.walking,args.walking/'learning'/(key+'.json'),ms,args.seconds)
            rows.append(r)
            print(key,ms,r['seconds'],np.round(r['com_delta_m'],3),r['forward_landings'],flush=True)
        results[key]=rows
    (HERE/'results/delay.json').write_text(json.dumps(dict(control_hz=50,physics_hz=1000,
       description='Pure constant delay after computation; no change to kinematics, torque, or reported reference observations. Nominal-floor starts with zero velocity, 200Hz footfall measurement. No CAD guard for these sensitivity trials.',trials=results),indent=2)+'\n')
