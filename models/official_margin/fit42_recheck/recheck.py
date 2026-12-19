"""Repeat the fit_42 PPO trials with only two spurious proxy collisions removed."""
import csv
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
import mujoco as mj
import numpy as np
from stable_baselines3 import PPO
import torch

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
TRAIN = PROJECT / 'fit_42' / 'training'
sys.path.insert(0, str(TRAIN))
from sensitivity import Trial
from learning.policy import WavePolicy
from control.rl.ppo import configuration, digest, episode

PAIRS = [('col_rear_tray', 'col_' + side + '_yaw_roll') for side in ('left', 'right')]
POLICY = TRAIN / 'runs' / 'pilot' / 'policy.zip'


class Probe(Trial):
    """Original 20 ms environment with per-substep measurements at 1 ms."""

    def __init__(self, corrected, ratio):
        super().__init__(randomize=False, seconds=20.0, torque_ratio=ratio)
        if corrected:
            spec = mj.MjSpec.from_file(str(self.scene))
            removed = []
            for pair in list(spec.pairs):
                name = (pair.geomname1, pair.geomname2)
                if name in PAIRS:
                    removed.append(name)
                    spec.delete(pair)
            assert sorted(removed) == sorted(PAIRS)
            m = spec.compile()
            original = self.model
            assert original.npair - m.npair == 2
            assert original.ngeom == m.ngeom
            assert all(original.geom(i).name == m.geom(i).name for i in range(m.ngeom))
            m.actuator_forcerange[:] *= ratio
            for field in ('body_mass', 'body_ipos', 'body_inertia', 'jnt_pos',
                          'key_qpos', 'key_ctrl', 'actuator_forcerange', 'actuator_gainprm',
                          'actuator_biasprm', 'actuator_trnid', 'geom_pos'):
                np.testing.assert_array_equal(getattr(m, field), getattr(original, field))
            self.model = m
            self.data = mj.MjData(m)
            self.measurement = mj.MjData(m)
            self.ref = WavePolicy(m, self.parameters)
        assert self.substeps == 20 and self.lag == 0 and not self.taper
        self.torque = []
        self.positions = []

    def _integrate(self, previous):
        for _ in range(self.substeps):
            mj.mj_step(self.model, self.data)
            self.torque.append(self.data.actuator_force.copy())
            self.positions.append(self.data.qpos[self.qa].copy())


def initial_contacts(env):
    m = env.model
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, env.key)
    mj.mj_forward(m, d)
    result = {}
    for contact in d.contact:
        pair = [m.geom(int(i)).name for i in contact.geom]
        for x, y in PAIRS:
            if set(pair) == {x, y}:
                result[y] = min(result.get(y, 0.), float(contact.dist * 1000))
    return result


def measure(env, policy, corrected, ratio):
    m = env.model
    contacts = initial_contacts(env)
    assert len(contacts) == (0 if corrected else 2)
    r, _ = episode(env, lambda obs, rng: policy.predict(obs, deterministic=True)[0], 42)
    tau = np.asarray(env.torque)
    q = np.degrees(np.asarray(env.positions))
    cap = float(env.rated[0])
    assert np.allclose(env.rated, cap)
    assert int(round(r['seconds'] / m.opt.timestep)) == len(tau)
    assert not env.data.warning.number.any()
    hit = np.abs(tau) >= cap - 1.e-6
    rms = np.sqrt(np.mean(tau**2, axis=0))
    rows = {}
    for i in range(m.nu):
        edge = np.diff(np.r_[False, hit[:, i], False].astype(int))
        duration = np.flatnonzero(edge == -1) - np.flatnonzero(edge == 1)
        rows[m.actuator(i).name] = dict(
            rms_Nm=float(rms[i]), peak_abs_Nm=float(np.abs(tau[:, i]).max()),
            at_cap_pct=float(100 * hit[:, i].mean()),
            longest_at_cap_ms=float(duration.max(initial=0) * m.opt.timestep * 1000),
            q_min_deg=float(q[:, i].min()), q_max_deg=float(q[:, i].max()))
    outside = np.any((q < np.degrees(env.envelope[:, 0])) | (q > np.degrees(env.envelope[:, 1])), axis=1)
    lengths = [float(np.linalg.norm(np.cross(env.data.xaxis[i],
                               env.data.xanchor[i + 1] - env.data.xanchor[i])) * 1000)
               for i in (m.joint('left_hip_pitch').id, m.joint('left_knee').id)]
    r.pop('example_footfalls', None)
    return dict(model='no_tray_bridge_proxy_pairs' if corrected else 'original',
                ratio=ratio, mass_kg=float(m.body_mass.sum()), cap_Nm=cap,
                explicit_pairs=int(m.npair), stand_proxy_distance_mm=contacts,
                pitch_axis_distances_mm=lengths, physics_steps=len(tau),
                samples_outside_walk_limits=int(outside.sum()), trial_50Hz=r, axes_1kHz=rows)


def main():
    torch.set_num_threads(1)
    policy = PPO.load(POLICY, device='cpu')
    records = []
    saved = json.loads((TRAIN / 'results' / 'sensitivity20.json').read_text())
    assert digest(POLICY) == saved['policy_sha256']
    for corrected in (False, True):
        for ratio in (1., .95, .90, .80):
            env = Probe(corrected, ratio)
            if not records:
                cfg = configuration(env)
                for key in ('scene_sha256', 'robot_sha256', 'teacher_sha256', 'walk_limits_sha256'):
                    assert saved['baseline'][key] == cfg[key]
            result = measure(env, policy, corrected, ratio)
            env.close()
            trial = result['trial_50Hz']
            if not corrected:
                ref = saved['tests']['baseline' if ratio == 1 else f'torque{round(ratio * 100)}']
                assert trial['reason'] == ref['reason'] and trial['seconds'] == ref['seconds']
                np.testing.assert_allclose(trial['displacement_m'], ref['displacement_m'], atol=1.e-6)
            records.append(result)
            print(result['model'], ratio, trial['reason'], trial['seconds'], flush=True)
    output = dict(original_configuration=cfg, policy_sha256=digest(POLICY),
                  removed_pairs_in_corrected_trials=PAIRS, tests=records)
    (HERE / 'trials.json').write_text(json.dumps(output, indent=2, allow_nan=False) + '\n')
    with (HERE / 'summary.csv').open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow('版本 力矩上限比例 轴上限Nm 时长s 前进m 侧移m 左膝RMS_Nm 右膝RMS_Nm 左膝达限百分比 右膝达限百分比 最长单膝达限ms 1ms超出步行区间采样数 终止原因 详情'.split())
        for result in records:
            trial = result['trial_50Hz']
            knees = [result['axes_1kHz'][s + '_knee'] for s in ('left', 'right')]
            w.writerow(['原模型' if result['model'] == 'original' else '排除两对凸包误碰',
                        result['ratio'], round(result['cap_Nm'], 7), trial['seconds'],
                        *[round(v, 6) for v in trial['displacement_m'][:2]],
                        *[round(v[k], 6) for k in ('rms_Nm', 'at_cap_pct') for v in knees],
                        round(max(v['longest_at_cap_ms'] for v in knees)),
                        result['samples_outside_walk_limits'], trial['reason'], trial['termination_detail']])


if __name__ == '__main__':
    main()
