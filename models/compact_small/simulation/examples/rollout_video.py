"""Record actual Gymnasium physics, with an optional trained policy and a horizontal push."""
import argparse
import json
import sys
from pathlib import Path

import imageio.v2 as iio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from training.env import MicroDuckEnv


def font(size):
    for path in ("/System/Library/Fonts/STHeiti Medium.ttc",
                 "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                 "C:/Windows/Fonts/msyh.ttc"):
        if Path(path).is_file():
            return ImageFont.truetype(path, size), True
    return ImageFont.load_default(size=size), False


def label_frame(frame, t, use_policy, force, tilt, load, duration):
    scene=Image.fromarray(frame).convert("RGB")
    image=Image.new("RGB",(scene.width+264,scene.height),(235,239,232))
    image.paste(scene,(0,0))
    draw=ImageDraw.Draw(image)
    x=scene.width+20
    headline,cn=font(24);sub,_=font(17);value,_=font(21);small,_=font(15)
    dark=(29,51,49); green=(42,108,90); rule=(190,203,191)
    def line(y):draw.line((x,y,image.width-18,y),fill=rule,width=1)
    draw.text((x,21),"MicroDuck  /  SM30BL",font=value,fill=dark)
    title=("PPO 双足平衡" if cn else "PPO balance") if use_policy else ("双脚站立" if cn else "Standing targets")
    draw.text((x,59),title,font=headline,fill=green)
    line(111)
    draw.text((x,129),"仿真时间" if cn else "Simulation time",font=small,fill=dark)
    draw.text((x,151),f"{t:4.2f} / {duration:.1f} s",font=value,fill=dark)
    draw.text((x,196),"相对初始站姿倾角" if cn else "Tilt from initial stance",font=small,fill=dark)
    draw.text((x,219),f"{tilt:4.1f}°",font=value,fill=dark)
    line(266)
    draw.text((x,280),"足底法向力" if cn else "Sole normal force",font=sub,fill=dark)
    for i,(name,f) in enumerate(zip(("左脚","右脚") if cn else ("Left","Right"),load)):
        y=317+i*41
        draw.text((x,y),name,font=small,fill=dark)
        draw.rectangle((x+54,y+6,x+136,y+14),fill=rule)
        draw.rectangle((x+54,y+6,x+54+82*min(1.,f/35),y+14),fill=green)
        draw.text((x+148,y-2),f"{f:4.1f} N",font=sub,fill=dark)
    line(400)
    draw.text((x,418),("横向推力" if cn else "Lateral push")+f"   {force:.1f} N",font=sub,fill=green if force else dark)
    return np.asarray(image)


def sole_loads(model, data, floor, groups):
    normal = np.zeros(2)
    wrench = np.empty(6)
    for i in range(data.ncon):
        c = data.contact[i]
        a,b = int(c.geom1),int(c.geom2)
        other = b if a==floor else a if b==floor else -1
        if other not in groups:
            continue
        mujoco.mj_contactForce(model, data, i, wrench)
        normal[groups[other]] += max(wrench[0],0.)
    return normal


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--policy",type=Path)
    parser.add_argument("--output",type=Path,required=True,help="Output .mp4 path")
    parser.add_argument("--seconds",type=float,default=6)
    parser.add_argument("--push",type=float,default=2.0,help="Lateral force [N] from 2.00 to 2.12 s")
    parser.add_argument("--cad-guard",action="store_true")
    parser.add_argument("--seed",type=int,default=37)
    args=parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    env=MicroDuckEnv(task="balance",perturbations=False,episode_seconds=args.seconds,cad_guard=args.cad_guard)
    obs,_=env.reset(seed=args.seed)
    policy=None
    if args.policy:
        from stable_baselines3 import PPO
        policy=PPO.load(str(args.policy),device="cpu")
    m,d=env.model,env.data
    torso=m.body("torso").id
    floor=m.geom("ground").id
    group={i: k for i in range(m.ngeom) for k,s in enumerate(("left","right"))
           if (m.geom(i).name or "").startswith(s+"_sole_")}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    m.vis.headlight.ambient[:]=[.38,.38,.38]
    m.vis.headlight.diffuse[:]=[.55,.55,.55]
    m.vis.headlight.specular[:]=[.04,.04,.04]
    camera=mujoco.MjvCamera(); mujoco.mjv_defaultCamera(camera)
    camera.type=mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:]=[0,0,.22]
    camera.distance=.78
    camera.elevation=-13
    camera.azimuth=145
    tilt0=d.xmat[torso].reshape(3,3)[:,2].copy()
    record=[]; upcoming=0.;fps=25
    with mujoco.Renderer(m,height=464,width=504) as renderer, iio.get_writer(
            str(args.output),fps=fps,codec="libx264",pixelformat="yuv420p",
            output_params=["-movflags","+faststart"],macro_block_size=1) as writer:
        while True:
            push=args.push if 2.-1e-8<=d.time<2.12-1e-8 else 0.
            action=policy.predict(obs,deterministic=True)[0] if policy is not None else np.zeros(15,dtype=np.float32)
            d.xfrc_applied[torso,:3]=[0.,push,0.]
            obs,_,terminated,truncated,info=env.step(action)
            tilt=float(np.degrees(np.arccos(np.clip(tilt0 @ d.xmat[torso].reshape(3,3)[:,2],-1,1))))
            load=sole_loads(m,d,floor,group)
            actual=float(d.xfrc_applied[torso,1])
            if abs(actual-push)>1e-6:
                raise RuntimeError("Environment replaced requested external push; update the recording interface")
            record.append([float(d.time),tilt,actual,*load.tolist()])
            if d.time+1e-8>=upcoming or terminated or truncated:
                camera.azimuth=110+50*min(d.time/args.seconds,1.)
                renderer.update_scene(d,camera=camera)
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION]=0
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=0
                img=label_frame(renderer.render(),d.time,policy is not None,actual,tilt,load,args.seconds)
                writer.append_data(img)
                if len(record)==1 or terminated or truncated: Image.fromarray(img).save(args.output.with_suffix(".png"))
                upcoming+=1/fps
            if terminated or truncated or d.time>=args.seconds-1e-8: break
    env.close()
    summary={"sample_count":len(record),"elapsed_sim_s":record[-1][0],"terminated":bool(terminated),
             "truncated":bool(truncated),"max_tilt_from_initial_deg":max(row[1] for row in record),
             "push_impulse_Ns":float(sum(r[2] for r in record)*record[-1][0]/len(record)),
             "cad_guard":args.cad_guard,"termination_reason":info["termination_reason"],"seed":args.seed,"policy":args.policy.name if args.policy else None}
    args.output.with_suffix(".json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary),flush=True)


if __name__=="__main__":
    main()
