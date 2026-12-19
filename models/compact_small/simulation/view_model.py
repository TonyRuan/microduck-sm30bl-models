"""Open the assembled SM30BL model in its supported stance, with live actuator controls."""
import time
from pathlib import Path

import mujoco
from mujoco import viewer


def main():
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parent / "model/scene.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("stand").id)
    mujoco.mj_forward(model, data)
    with viewer.launch_passive(model, data) as window:
        with window.lock():
            window.cam.lookat[:] = data.xipos[model.body("torso").id]
            window.cam.distance = .87
            window.cam.azimuth = 135
            window.cam.elevation = -13
        while window.is_running():
            start = time.perf_counter()
            # Decouple GUI synchronization frequency from the 500 Hz physics.
            with window.lock():
                mujoco.mj_step(model, data, nstep=8)
            window.sync()
            time.sleep(max(0., 8*model.opt.timestep - (time.perf_counter() - start)))


if __name__ == "__main__":
    main()
