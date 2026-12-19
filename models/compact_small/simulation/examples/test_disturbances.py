"""Compare deterministic balance policies in held-out constant-parameter scenarios."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from training.env import MicroDuckEnv


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--policy",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--cad-guard",action="store_true")
    args=parser.parse_args()
    from stable_baselines3 import PPO
    learned=PPO.load(str(args.policy),device="cpu")
    env=MicroDuckEnv(task="balance",episode_seconds=5.,perturbations=False,cad_guard=args.cad_guard)
    model=env.model
    friction=model.geom_friction.copy()
    pair_friction=model.pair_friction.copy()
    limits=model.actuator_forcerange.copy()
    ground=model.geom("ground").id
    affected=(model.geom_contype!=0)|(model.geom_conaffinity!=0)
    floor_pairs=(model.pair_geom1==ground)|(model.pair_geom2==ground)
    scenarios=[("nominal",1.,None,0.),("side_push",1.,None,6.),
               ("low_friction",1.,.22,6.),("lower_motor_authority",.80,None,6.)]
    rows=[]
    for label,ratio,mu,force in scenarios:
        model.actuator_forcerange[:]=limits*ratio
        model.geom_friction[:]=friction
        model.pair_friction[:]=pair_friction
        if mu is not None:
            model.geom_friction[affected,0]=mu
            model.pair_friction[floor_pairs,:2]=mu
        for kind in ("standing_targets","ppo"):
            obs,info=env.reset(seed=7201)
            max_tilt=max_force=0.
            contact_count=n=0;impulse=0.;min_height=1e6
            peak_velocity=0.
            while True:
                pushing=1.5-1e-8<=env.data.time<1.66-1e-8
                env.data.xfrc_applied[env.torso_id,:3]=[0.,force if pushing else 0.,0.]
                act=(np.zeros(15,dtype=np.float32) if kind=="standing_targets"
                     else learned.predict(obs,deterministic=True)[0])
                obs,_,ended,timeout,info=env.step(act)
                n+=1;impulse+=float(env.data.xfrc_applied[env.torso_id,1])*env.dt
                max_tilt=max(max_tilt,info["torso_tilt_error_deg"])
                max_force=max(max_force,info["peak_joint_torque_nm"])
                contact_count+=bool(np.all(info["sole_contact"]))
                min_height=min(min_height,info["height_m"])
                peak_velocity=max(peak_velocity,float(np.linalg.norm(info["com_velocity_world_m_s"][:2])))
                if ended or timeout:break
            rows.append(dict(scenario=label,controller=kind,motor_limit_scale=ratio,
                             floor_sliding_coefficient=mu,scheduled_push_y_N=force,impulse_y_Ns=round(impulse,5),
                             max_tilt_from_reference_deg=round(max_tilt,4),max_abs_motor_Nm=round(max_force,5),
                             both_soles_fraction=round(contact_count/n,4),seconds=round(info["time_s"],4),
                             min_com_height_m=round(min_height,5),peak_horizontal_speed_m_s=round(peak_velocity,5),
                             displacement_xyz_m=np.round(info["com_displacement_m"],6).tolist(),
                             reached_horizon=bool(timeout and not ended),reason=info["termination_reason"]))
    env.close()
    out=dict(method="Same held-out 5s static reset, no random kicks. At 1.50–1.66 s apply a lateral world-space force at the torso COM in three scenarios. Ground sliding friction uses both contact participants. Lower authority is an illustrative torque cap, not a calibrated second motor.",
             cad_guard=args.cad_guard,policy_sha256=digest(args.policy),robot_xml_sha256=digest(ROOT/"model/robot.xml"),
             scene_xml_sha256=digest(ROOT/"model/scene.xml"),rows=rows)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(out,indent=2)+"\n")
    print([(r["scenario"],r["controller"],r["seconds"],r["reason"]) for r in rows],flush=True)


if __name__=="__main__":
    main()
