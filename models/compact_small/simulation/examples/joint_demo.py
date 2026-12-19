"""Record five free-base commissioning motions and their measured hinge angles."""
import argparse
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import sys

import imageio.v2 as iio
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageOps

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from examples.rollout_video import font, sole_loads

FONT = lru_cache(maxsize=None)(font)
INK = (35, 49, 48)
GREEN = (30, 97, 82)
PAPER = (236, 241, 234)
GRID = (190, 203, 192)
STAGE_SECONDS = 2.0
FPS = 25


@dataclass(frozen=True)
class Motion:
    title: tuple
    label: tuple
    targets: dict
    look: tuple
    distance: float
    azimuth: float
    elevation: float


MOTIONS = (
    Motion(("张嘴", "Open beak"), ("嘴部", "Beak"), {"mouth": 24}, (-.016, 0, .361), .33, 108, -6),
    Motion(("转头", "Turn head"), ("头部偏航", "Head yaw"), {"head_yaw": 5}, (-.023, 0, .327), .45, 170, -15),
    Motion(("点头", "Nod"), ("头部俯仰", "Head pitch"), {"head_pitch": 8, "neck_pitch": -2},
           (-.019, 0, .326), .47, 96, -5),
    Motion(("侧倾", "Tilt head"), ("头部侧倾", "Head roll"), {"head_roll": 4},
           (-.026, 0, .335), .45, 182, -6),
    Motion(("屈膝", "Bend knees"), ("左膝", "Left knee"),
           {"left_knee": 14, "right_knee": -14, "left_hip_pitch": 7, "right_hip_pitch": -7,
            "left_ankle": 7, "right_ankle": -7}, (-.032, 0, .212), .76, 116, -10),
)


def tr(labels):
    return labels[0] if FONT(20)[1] else labels[1]


def write(draw, at, labels, size, color=INK):
    text = tr(labels) if isinstance(labels, tuple) else labels
    draw.text(at, text, font=FONT(size)[0], fill=color, anchor="lt")


def frame_with_measurements(frame, motion, history, angles, loads, elapsed):
    width, height = frame.size
    image = Image.new("RGB", (width + 266, height), PAPER)
    image.paste(frame, (0, 0))
    draw = ImageDraw.Draw(image)
    x = width + 19
    write(draw, (x, 24), "MicroDuck / SM30BL", 21)
    write(draw, (x, 66), motion.title, 36, GREEN)
    write(draw, (x, 121), f"{tr(motion.label)}   {angles[-1]:+.1f}°", 23)
    write(draw, (x, 157), ("仿真角度，相对初始站姿", "Sim angle from initial stance"), 15)
    top, bottom, right = 201, 256, image.width - 23
    for y in (top, bottom):
        draw.line((x, y, right, y), fill=GRID)
    maximum = next(iter(motion.targets.values()))
    if len(history) > 1:
        points = [(x + t / STAGE_SECONDS * (right-x),
                   bottom - np.clip(q / maximum, -.05, 1.02) * (bottom-top))
                  for t, q in zip(history, angles)]
        draw.line(points, fill=GREEN, width=3)
        px, py = points[-1]
        draw.ellipse((px-3, py-3, px+3, py+3), fill=GREEN)
    write(draw, (x, bottom+8), "0 s", 13)
    write(draw, (right-20, bottom+8), "2 s", 13)
    write(draw, (x, 312), ("足底法向力", "Sole normal force"), 17, GREEN)
    for i, (side, val) in enumerate(zip((("左", "L"), ("右", "R")), loads)):
        write(draw, (x + i*112, 345), f"{tr(side)}  {val:.1f} N", 18)
    draw.line((x, 397, right, 397), fill=GRID)
    write(draw, (x, 414), ("仿真时间", "Sim time"), 15)
    write(draw, (x+111, 412), f"{elapsed:04.1f} / 10 s", 18)
    return np.asarray(image)


def cover(samples, path):
    out = Image.new("RGB", (1038, 576), PAPER)
    draw = ImageDraw.Draw(out)
    write(draw, (20, 22), "MicroDuck / SM30BL", 30)
    write(draw, (398, 26), ("关节动作仿真", "Simulated joint motions"), 25, GREEN)
    write(draw, (20, 70), ("各动作进行至 1 秒时的仿真画面，角度相对初始站姿。",
                          "Each motion at 1 s. Angles are measured from the initial stance."), 17)
    slots = [(20, 111, 478, 446), (511, 111, 247, 217), (771, 111, 247, 217),
             (511, 340, 247, 217), (771, 340, 247, 217)]
    for i, ((frame, value), (x, y, width, height)) in enumerate(zip(samples, slots)):
        bar = 49 if i == 0 else 31
        # Preserve all recorded geometry, including both feet in the last shot.
        picture = ImageOps.contain(frame, (width, height-bar), Image.Resampling.LANCZOS)
        out.paste((43, 57, 57), (x, y, x+width, y+height-bar))
        out.paste(picture, (x + (width-picture.width)//2, y + (height-bar-picture.height)//2))
        out.paste((214, 225, 214), (x, y+height-bar, x+width, y+height))
        title, label = tr(MOTIONS[i].title), tr(MOTIONS[i].label)
        write(draw, (x+11, y+height-bar+(11 if i == 0 else 7)), f"{title}   {label}  {value:+.1f}°",
              22 if i == 0 else 16)
    out.save(path, optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"results/joints.mp4",
                        help="Write the MP4 and an adjacent PNG contact sheet.")
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)

    spec = mj.MjSpec.from_file(str(ROOT/"model/scene.xml"))
    spec.add_texture(name="demo_sky", type=mj.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT, width=64, height=256,
                     rgb1=[.20, .29, .32], rgb2=[.43, .51, .49])
    model = spec.compile()
    model.vis.headlight.ambient[:] = .36
    model.vis.headlight.diffuse[:] = .42
    model.vis.headlight.specular[:] = .04
    model.light_diffuse[:] *= .82
    model.vis.rgba.haze[:] = [.29, .37, .37, 1.]
    model.vis.rgba.fog[:] = [.29, .37, .37, 1.]
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("stand").id)
    mj.mj_forward(model, data)
    ctrl0 = data.ctrl.copy()
    q0 = data.qpos.copy()
    floor = model.geom("ground").id
    soles = {i: side for i in range(model.ngeom) for side, prefix in enumerate(("left_sole_", "right_sole_"))
             if model.geom(i).name.startswith(prefix)}
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    camera.type = mj.mjtCamera.mjCAMERA_FREE
    steps = round(STAGE_SECONDS / model.opt.timestep)
    render_stride = round(1 / FPS / model.opt.timestep)
    sample_stride = round(.02 / model.opt.timestep)
    samples = []
    with mj.Renderer(model, width=550, height=456) as renderer, iio.get_writer(
            str(args.output), fps=FPS, codec="libx264", pixelformat="yuv420p", macro_block_size=1,
            ffmpeg_log_level="error", output_params=["-crf", "22", "-movflags", "+faststart"]) as writer:
        for motion in MOTIONS:
            camera.lookat[:] = motion.look
            camera.distance, camera.azimuth, camera.elevation = motion.distance, motion.azimuth, motion.elevation
            delta = np.zeros(model.nu)
            for joint, target in motion.targets.items():
                delta[model.actuator(joint).id] = np.deg2rad(target)
            primary = next(iter(motion.targets))
            q_index = model.joint(primary).qposadr[0]
            history, angles = [], []
            for i in range(steps):
                profile = .5 * (1 - np.cos(2 * np.pi * i / steps))
                data.ctrl[:] = ctrl0 + profile * delta
                mj.mj_step(model, data)
                if i % sample_stride == 0:
                    mj.mj_forward(model, data)
                if i % render_stride:
                    continue
                local_time = (i+1) * model.opt.timestep
                history.append(local_time)
                angles.append(float(np.rad2deg(data.qpos[q_index] - q0[q_index])))
                loads = sole_loads(model, data, floor, soles)
                renderer.update_scene(data, camera=camera)
                renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
                renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
                frame = Image.fromarray(renderer.render())
                writer.append_data(frame_with_measurements(frame, motion, history, angles, loads, data.time))
                if i == steps//2:
                    samples.append((frame.copy(), angles[-1]))
    cover(samples, args.output.with_suffix(".png"))
    print(f"{data.time:.3f} simulated seconds; {', '.join(f'{angle:.1f}°' for _, angle in samples)}")


if __name__ == "__main__":
    main()
