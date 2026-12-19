"""Apply the fitted policy to a free, torque-limited robot and save the actual command stream."""
import argparse
from pathlib import Path

import mujoco as mj
import numpy as np

from policy import WavePolicy

HERE=Path(__file__).resolve().parent


def run(scene,params,seconds=20.,dv=(0.,0.)):
    m=mj.MjModel.from_xml_path(str(scene))
    d=mj.MjData(m)
    observed=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id)
    d.qvel[:2]=dv
    mj.mj_forward(m,d)
    policy=WavePolicy(m,params);policy.reset(d)
    n=round(seconds/policy.dt)
    commands,q,com,torso_mat=[],[],[],[]
    for _ in range(n):
        d.ctrl[:]=policy.act(d)
        commands.append(d.ctrl.copy())
        mj.mj_step(m,d,nstep=policy.physics_steps)
        mj.mj_copyState(m,d,observed,mj.mjtState.mjSTATE_INTEGRATION)
        mj.mj_forward(m,observed)
        com.append(observed.subtree_com[policy.torso].copy())
        torso_mat.append(observed.xmat[policy.torso].reshape(3,3).copy())
        q.append(d.qpos.copy())
    return dict(ctrl=np.asarray(commands),qpos=np.asarray(q),com=np.asarray(com),torso_matrix=np.asarray(torso_mat),dt=policy.dt,initial_horizontal_velocity_m_s=np.asarray(dv))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path,default=HERE.parent/'model/scene.xml')
    parser.add_argument('--params',type=Path,default=HERE/'parameters.json')
    parser.add_argument('--seconds',type=float,default=20.)
    parser.add_argument('--vx',type=float,default=0.)
    parser.add_argument('--vy',type=float,default=0.)
    parser.add_argument('--out',type=Path,required=True)
    a=parser.parse_args()
    out=run(a.scene.resolve(),a.params.resolve(),a.seconds,(a.vx,a.vy))
    a.out.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(a.out,**out)
    print('COM displacement (m)',out['com'][-1]-out['com'][0])
