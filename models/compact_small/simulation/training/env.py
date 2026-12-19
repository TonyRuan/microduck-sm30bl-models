"""Floating-base MicroDuck balance and low-speed command tracking in MuJoCo."""
from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np


SCENE = Path(__file__).resolve().parents[1] / "model" / "scene.xml"

# Local policy action bounds about the CAD standing pose, in degrees. Combined
# poses within these bounds still need the collision/contact solver.
BALANCE_DEG = {
    "hip_yaw": 3, "hip_roll": 4, "hip_pitch": 6, "knee": 8, "ankle": 6,
    "neck_pitch": 3, "head_pitch": 4, "head_yaw": 4, "head_roll": 3, "mouth": 6,
}
TRACK_DEG = {
    "hip_yaw": 5, "hip_roll": 6, "hip_pitch": 15, "knee": 20, "ankle": 12,
    "neck_pitch": 3, "head_pitch": 4, "head_yaw": 4, "head_roll": 3, "mouth": 6,
}


def _id(model, kind, name):
    value = mujoco.mj_name2id(model, kind, name)
    if value < 0:
        raise ValueError(f"Missing {kind.name} named {name!r} in the supplied MJCF")
    return value


class MicroDuckEnv(gym.Env):
    """One action per release-order CAD joint. Zero action holds the stand key."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(self, task="balance", *, model_path=SCENE, episode_seconds=8.0,
                 perturbations=True, render_mode=None, cad_guard=False):
        super().__init__()
        if task not in {"balance", "track"}:
            raise ValueError("task must be 'balance' or 'track'")
        if render_mode not in (None, "rgb_array"):
            raise ValueError("render_mode must be None or 'rgb_array'")
        if not np.isfinite(episode_seconds) or episode_seconds <= 0:
            raise ValueError("episode_seconds must be finite and positive")
        self.task = task
        self.render_mode = render_mode
        self.perturbations = bool(perturbations)
        self.model_path = Path(model_path).resolve()
        self.model = mujoco.MjModel.from_xml_path(str(self.model_path))
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.frame_skip = round(0.02 / m.opt.timestep)
        self.dt = float(self.frame_skip * m.opt.timestep)
        if self.frame_skip < 1 or not np.isclose(self.dt, 0.02):
            raise ValueError("The MJCF timestep must divide the 20 ms controller period")
        self.max_steps = max(1, round(episode_seconds / self.dt))
        self.stand_id = _id(m, mujoco.mjtObj.mjOBJ_KEY, "stand")
        self.root_id = _id(m, mujoco.mjtObj.mjOBJ_JOINT, "root")
        self.root_qvel = m.jnt_dofadr[self.root_id]
        self.torso_id = _id(m, mujoco.mjtObj.mjOBJ_BODY, "torso")
        self.ground_id = _id(m, mujoco.mjtObj.mjOBJ_GEOM, "ground")
        self.imu_id = _id(m, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self.sole_sites = [_id(m, mujoco.mjtObj.mjOBJ_SITE, side+"_sole") for side in ("left", "right")]
        gyro = _id(m, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
        self.gyro_slice = slice(m.sensor_adr[gyro], m.sensor_adr[gyro]+3)
        self.feet = {}
        self.foot_shells = set()
        for i in range(m.ngeom):
            name = m.geom(i).name
            for side, prefix in enumerate(("left", "right")):
                if name.startswith(prefix+"_sole_"):
                    self.feet[i] = side
                if name == prefix+"_foot_shell":
                    self.foot_shells.add(i)
        if set(self.feet.values()) != {0, 1}:
            raise ValueError("Both left_sole_* and right_sole_* contact geoms are required")
        joint_ids = m.actuator_trnid[:,0]
        if m.nu != 15 or len(set(joint_ids)) != m.nu or np.any(m.jnt_type[joint_ids] != mujoco.mjtJoint.mjJNT_HINGE):
            raise ValueError("Expected 15 independently driven hinge joints")
        self.joint_names = tuple(m.joint(int(j)).name for j in joint_ids)
        self.guard = None
        if cad_guard:
            from cad_guard import CadGuard
            self.guard = CadGuard()
            if set(self.guard.joint_names) != set(self.joint_names):
                raise ValueError("CAD guard and MJCF must expose the same 15 joint names")
            self.guard_order = [self.joint_names.index(n) for n in self.guard.joint_names]
        self.qadr = m.jnt_qposadr[joint_ids]
        self.vadr = m.jnt_dofadr[joint_ids]
        self.lower, self.upper = m.jnt_range[joint_ids].T
        bounds = BALANCE_DEG if task == "balance" else TRACK_DEG
        roles = [n.removeprefix("left_").removeprefix("right_") for n in self.joint_names]
        self.amplitude = np.deg2rad([bounds[r] for r in roles])
        self.qref = m.key_qpos[self.stand_id, self.qadr].copy()
        self.ctrl_ref = m.key_ctrl[self.stand_id].copy()
        self.preload = self.ctrl_ref - self.qref
        self.ctrl_low, self.ctrl_high = m.actuator_ctrlrange.T
        if not m.actuator_forcelimited.all() or not m.actuator_ctrllimited.all():
            raise ValueError("The supplied model must limit both actuator forces and position targets")
        self.max_target_rate = np.deg2rad(120.)  # Conservative software target rate, independent of shaft motion.
        self.action_space = spaces.Box(-1., 1., shape=(m.nu,), dtype=np.float32)
        # All frames and scales are documented in README.md. Limits make rollout
        # serialization deterministic even during a fall.
        self.observation_space = spaces.Box(-10., 10., shape=(3+3+3+1+2+2+1+2+3*m.nu,), dtype=np.float32)
        self._renderer = None
        self._contact_buf = np.empty(6)
        self._vel_buf = np.empty(6)
        self._ready = False

    def _up(self):
        # Third row = global +Z expressed in the IMU frame.
        return self.data.site_xmat[self.imu_id].reshape(3,3)[2].copy()

    def _read_contacts(self):
        forces = np.zeros(2)
        body_hit = False
        for idx, contact in enumerate(self.data.contact):
            g1, g2 = contact.geom
            if self.ground_id not in (g1, g2):
                continue
            other = g2 if g1 == self.ground_id else g1
            mujoco.mj_contactForce(self.model, self.data, idx, self._contact_buf)
            normal = max(float(self._contact_buf[0]), 0.0)
            if other in self.feet:
                forces[self.feet[other]] += normal
            elif other not in self.foot_shells and normal > 1.0:
                body_hit = True
        return forces, body_hit

    def _slip(self):
        speeds = []
        for site, force in zip(self.sole_sites, self.forces):
            if force > 1.:
                mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_SITE, site, self._vel_buf, 0)
                speeds.append(np.linalg.norm(self._vel_buf[3:5]))
        return float(np.mean(speeds)) if speeds else 0.

    def _observe(self):
        d = self.data
        t = self.steps*self.dt
        self.com = d.subtree_com[self.torso_id].copy()
        self.offset = self.com - self.origin
        self.error = self.offset[:2] - np.array([self.command*t, 0.])
        self.up = self._up()
        self.tilt = float(np.arccos(np.clip(self.up @ self.up_ref,-1.,1.)))
        self.forces, self.body_hit = self._read_contacts()
        self.slip = self._slip()
        forward_xy = d.xmat[self.torso_id].reshape(3,3)[:2,0]
        heading = forward_xy/max(float(np.linalg.norm(forward_xy)),1e-9)
        obs = np.concatenate([
            self.up, d.sensordata[self.gyro_slice]/4., self.velocity/.5,
            [self.offset[2]/.1], self.error/.2, self.forces/self.weight, [self.command/.1], heading,
            (d.qpos[self.qadr]-self.qref)/self.amplitude, d.qvel[self.vadr]/6.,
            (self.target - self.ctrl_ref)/self.amplitude,
        ])
        return np.clip(obs,-10.,10.).astype(np.float32)

    def _info(self):
        return {
            "time_s": float(self.data.time), "step": self.steps,
            "torso_tilt_error_deg": float(np.rad2deg(self.tilt)), "height_m": float(self.com[2]),
            "com_displacement_m": self.offset.copy(), "com_velocity_world_m_s": self.velocity.copy(),
            "command_m_s": self.command, "sole_contact": (self.forces>1.).copy(),
            "sole_normal_force_n": self.forces.copy(), "support_slip_m_s": self.slip,
            "other_body_on_ground": self.body_hit, "cad_contact_pairs": self.cad_pairs,
            "termination_reason": self.reason,
            "peak_joint_torque_nm": float(np.max(np.abs(self.data.actuator_force))),
            "push_force_n": self.applied_push.copy(),
        }

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = {} if options is None else options
        unsupported = set(options) - {"command_m_s"}
        if unsupported:
            raise ValueError(f"Unknown reset options: {sorted(unsupported)}")
        self.command = float(options.get("command_m_s", 0. if self.task=="balance" else .05))
        if not np.isfinite(self.command) or abs(self.command)>.1 or (self.task=="balance" and self.command!=0.):
            raise ValueError("Use 0 for balance, or a command within [-0.10, 0.10] m/s for track")
        mujoco.mj_resetDataKeyframe(self.model,self.data,self.stand_id)
        if self.perturbations:
            self.data.qvel[self.root_qvel:self.root_qvel+2] = self.np_random.uniform(-.015,.015,size=2)
            self.data.qvel[self.root_qvel+3:self.root_qvel+5] = self.np_random.uniform(-.025,.025,size=2)
        mujoco.mj_forward(self.model,self.data)
        self.origin = self.data.subtree_com[self.torso_id].copy()
        self.up_ref = self._up()
        self.weight = float(self.model.body_subtreemass[self.torso_id]*np.linalg.norm(self.model.opt.gravity))
        self.velocity = np.zeros(3)
        self.target = self.ctrl_ref.copy()
        self.steps = 0
        self.applied_push = np.zeros(3)
        self.push_left = 0
        self.next_push = int(self.np_random.integers(45,91))
        self.reason = None
        self.cad_pairs = []
        if self.guard is not None:
            self.cad_pairs = self.guard.contacts(self.data.qpos[self.qadr][self.guard_order])
            if self.cad_pairs:
                raise ValueError(f"CAD contact at reset: {self.cad_pairs}")
        self._ready = True
        obs = self._observe()
        return obs, self._info()

    def _push(self):
        if self.perturbations and self.steps>=self.next_push:
            direction = self.np_random.uniform(-np.pi,np.pi)
            magnitude = self.np_random.uniform(1.5,4.)
            self.applied_push = magnitude*np.array([np.cos(direction),np.sin(direction),0.])
            self.push_left = int(self.np_random.integers(4,8))
            self.next_push = self.steps+int(self.np_random.integers(75,151))
        if self.push_left == 0:
            self.applied_push[:] = 0.
        else:
            self.push_left -= 1

    def step(self, action):
        if not self._ready:
            raise gym.error.ResetNeeded("Call reset before stepping or after episode completion")
        a = np.asarray(action,dtype=np.float64)
        if a.shape != (self.model.nu,) or not np.isfinite(a).all():
            raise ValueError("Actions must be a finite 15-vector in actuator order")
        qgoal = np.clip(self.qref+np.clip(a,-1.,1.)*self.amplitude, self.lower, self.upper)
        goal = np.clip(qgoal+self.preload,self.ctrl_low,self.ctrl_high)
        delta = np.clip(goal-self.target,-self.max_target_rate*self.dt,self.max_target_rate*self.dt)
        self.target += delta
        self.data.ctrl[:] = self.target
        prev_com = self.com.copy()
        self._push()
        # Retain caller-specified external loads, so held-out pushes can be tested
        # without changing the policy or training disturbance distribution.
        self.data.xfrc_applied[self.torso_id,:3] += self.applied_push
        mujoco.mj_step(self.model,self.data,nstep=self.frame_skip)
        mujoco.mj_forward(self.model,self.data)
        self.data.xfrc_applied[self.torso_id,:3] -= self.applied_push
        self.steps += 1
        self.velocity = (self.data.subtree_com[self.torso_id]-prev_com)/self.dt
        obs = self._observe()
        upright = np.exp(-(self.tilt/.23)**2)
        speed = np.exp(-((self.velocity[0]-self.command)/(.10 if self.task=="balance" else .045))**2
                       -(self.velocity[1]/.10)**2)
        location = np.exp(-np.sum((self.error/np.array([.065,.065]))**2))
        height = np.exp(-(self.offset[2]/.04)**2)
        rate = np.mean((delta/(self.max_target_rate*self.dt))**2)
        forces = self.model.actuator_forcerange
        effort = np.mean((self.data.actuator_force/np.max(np.abs(forces),axis=1))**2)
        stance = float(np.mean(self.forces>1.))
        if self.task=="balance":
            reward = .32*upright+.25*location+.14*speed+.14*height+.15*stance
        else:
            reward = .23*upright+.50*speed+.18*location+.09*height
        reward -= .03*rate+.03*effort+.07*np.clip(self.slip/.08,0.,1.)
        if self.guard is not None:
            self.cad_pairs = self.guard.contacts(self.data.qpos[self.qadr][self.guard_order])
        if self.cad_pairs:
            self.reason = "cad_contact"
        elif self.body_hit:
            self.reason = "nonfoot_ground_contact"
        elif self.tilt>np.deg2rad(50.):
            self.reason = "excessive_tilt"
        elif self.com[2]<.63*self.origin[2]:
            self.reason = "low_com"
        terminated = self.reason is not None
        truncated = self.steps>=self.max_steps and not terminated
        if truncated:
            self.reason = "time_limit"
        if terminated:
            reward -= 2.
        self._ready = not (terminated or truncated)
        return obs, float(reward), bool(terminated), bool(truncated), self._info()

    def render(self):
        if self.render_mode != "rgb_array":
            return None
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model,height=360,width=480)
        camera = mujoco.MjvCamera()
        camera.lookat[:] = self.data.subtree_com[self.torso_id]
        camera.distance = 1.0
        camera.azimuth = 128
        camera.elevation = -10
        self._renderer.update_scene(self.data,camera=camera)
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer=None
