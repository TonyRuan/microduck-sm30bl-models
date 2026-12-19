"""Full P3 MuJoCo replay with external 50 Hz policy calls, actuator variation and flight detection."""

import copy
import json
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

if __package__:
    from .domain import DEG, RATED, SPEED, XML, set_domain
    from .policy import Hop
else:
    from domain import DEG, RATED, SPEED, XML, set_domain
    from policy import Hop


def save(f, a):
    f.write_text(
        json.dumps(
            a,
            ensure_ascii=False,
            indent=1,
            allow_nan=False,
            default=lambda x: x.tolist(),
        )
        + "\n"
    )


class Plant:
    def __init__(self, xml=XML):
        self.template = m = mj.MjModel.from_xml_path(str(xml))
        assert (m.nq, m.nv, m.nu, m.neq, m.nmocap) == (22, 21, 15, 0, 0) and m.jnt_type[
            0
        ] == mj.mjtJoint.mjJNT_FREE
        assert np.array_equal(m.actuator_trnid[:, 0], np.arange(1, 16))
        self.ground = m.geom("ground").id
        self.names = [m.actuator(i).name for i in range(m.nu)]
        lim = json.loads((Path(xml).parent / "bounds.json").read_text())
        self.bounds = np.deg2rad([lim[name] for name in self.names])
        self.tags = np.full(m.ngeom, -1, int)
        self.mesh = []
        for side, s in enumerate(["left", "right"]):
            g = m.geom("vis_" + s + "_foot").id
            mesh = m.geom_dataid[g]
            adr = m.mesh_vertadr[mesh]
            vertices = m.mesh_vert[adr : adr + m.mesh_vertnum[mesh]].astype(float)
            self.mesh.append((g, vertices))
            for i in range(m.ngeom):
                if m.geom(i).name.startswith(s + "_sole_"):
                    self.tags[i] = side

    def run(self, a, offset=None, trace=None, repeat=1, dt=0.001):
        m = copy.copy(self.template)
        m.opt.timestep = dt
        d = set_domain(m, a)
        per = round(0.02 / dt)
        n = Hop.frames * per
        limit = m.actuator_forcerange[:, 1].copy()
        speed_cap = SPEED * a["rpm"]
        delay = round(a["delay"] * 0.001 / dt)
        assert 0 <= delay < per
        beta = np.exp(-dt / (0.001 * a["lag"])) if a["lag"] else 0.0
        # History is retained across successive jumps, including the command delay line.
        pending = np.tile(d.ctrl, (delay, 1))
        command = d.ctrl.copy()
        applied = command.copy()
        ctrl0 = command.copy()
        policy = Hop(m, offset)
        rng = np.random.default_rng(a.get("noise_seed", 0))

        def advance():
            v = d.qvel[6:]
            cap = m.actuator_forcerange
            cap[:, 1] = np.minimum(
                limit, np.maximum(0.0, 3 * RATED * (1.0 - v / speed_cap))
            )
            cap[:, 0] = -np.minimum(
                limit, np.maximum(0.0, 3 * RATED * (1.0 + v / speed_cap))
            )
            mj.mj_step(m, d)

        for _ in range(round(a["settled"] * 0.001 / dt)):
            advance()
        N = n * repeat
        ctrl = np.empty((N, 15))
        targets = np.empty((N, 15))
        qpos = np.empty((N, 22))
        qvel = np.empty((N, 21))
        tau = np.empty((N, 15))
        com = np.empty((N, 3))
        vcom = np.empty((N, 3))
        tilt = np.empty(N)
        touch = np.zeros(N, bool)
        clear = np.empty((N, 2))
        loads = np.zeros((N, 2))
        other = np.zeros(N, bool)
        feet = np.empty((N, 2, 3))
        skips = []
        levels = []
        buf = np.empty(6)
        for k in range(0, N, per):
            if k % n == 0:
                policy.reset(d)
            if "noise_seed" in a:
                obs = SimpleNamespace(qpos=d.qpos.copy(), qvel=d.qvel)
                obs.qpos[7:] += rng.normal(0.0, a["noise_deg"] * DEG, 15)
            else:
                obs = d
            nxt = policy.act(obs)
            targets[k : k + per] = nxt
            if k % n == n - per:
                skips.append(policy.skipped)
                levels.append(policy.level)
            fresh = (
                nxt - (nxt - command) * (np.arange(per - 1, -1, -1)[:, None] / per)
                if a["interp"]
                else np.tile(nxt, (per, 1))
            )
            if delay:
                inp = np.vstack([pending, fresh[:-delay]])
                pending = fresh[-delay:].copy()
            else:
                inp = fresh
            command = nxt
            for j, v in enumerate(inp):
                i = k + j
                applied = (1.0 - beta) * v + beta * applied if beta else v
                ctrl[i] = d.ctrl[:] = applied
                qpos[i] = d.qpos
                qvel[i] = d.qvel
                advance()
                mj.mj_subtreeVel(m, d)
                tau[i] = d.actuator_force
                com[i] = d.subtree_com[1]
                vcom[i] = d.subtree_linvel[1]
                tilt[i] = policy.ori @ d.xmat[1].reshape(3, 3)[2]
                touch[i] = bool(d.ncon)
                feet[i] = d.site_xpos[1:3]
                for foot, (g, vertices) in enumerate(self.mesh):
                    clear[i, foot] = d.geom_xpos[g, 2] + np.min(
                        vertices @ d.geom_xmat[g].reshape(3, 3)[2]
                    )
                for p, c in enumerate(d.contact):
                    l, r = c.geom
                    foot = self.tags[r if l == self.ground else l]
                    if foot < 0 or self.ground not in c.geom:
                        other[i] = True
                        continue
                    mj.mj_contactForce(m, d, p, buf)
                    loads[i, foot] += max(buf[0], 0.0)
        assert not d.warning.number.any()
        tilt = np.arccos(np.clip(tilt, -1.0, 1.0))
        vel = qvel[:, 6:]
        req = (ctrl - qpos[:, 7:]) * m.actuator_gainprm[
            :, 0
        ] + vel * m.actuator_biasprm[:, 2]
        cap = np.minimum(
            limit, np.maximum(0.0, 3 * RATED * (1.0 - np.sign(req) * vel / speed_cap))
        )
        np.testing.assert_allclose(
            tau, np.sign(req) * np.minimum(np.abs(req), cap), atol=1e-8
        )
        du = abs(np.diff(np.vstack([ctrl0, targets[::per]]), axis=0)).max()
        assert du <= policy.slew + 1e-9
        t = np.arange(N) * dt
        if trace:
            np.savez_compressed(
                trace,
                t=t,
                qpos=qpos,
                qvel=qvel,
                torque=tau,
                ctrl=ctrl,
                target=targets,
                requested=req,
                com=com,
                vcom=vcom,
                clear=clear,
                loads=loads,
                contact=touch,
                tilt=tilt,
                sole=feet,
                actuators=self.names,
            )
        result = []
        for rep in range(repeat):
            a0 = n * rep
            end = a0 + n
            sl = slice(a0, end)
            begin = a0 + per * Hop.warm_frames
            air = (np.min(clear[sl], axis=1) > 0.0) & ~touch[sl]
            events = []
            for j, k in np.flatnonzero(
                np.diff(np.r_[False, air, False].astype(int))
            ).reshape(-1, 2):
                j += a0
                k += a0
                if (
                    j < begin
                    or j >= begin + 0.70 / dt
                    or k >= end
                    or (k - j) * dt < 0.002
                ):
                    continue
                z = com[j:k, 2]
                vz = vcom[j, 2]
                dur = (k - j) * dt
                tt = np.arange(k - j) * dt
                events.append(
                    dict(
                        start_s=t[j],
                        flight_ms=dur * 1e3,
                        takeoff_m_s=vz,
                        rise_mm=(z.max() - z[0]) * 1000,
                        clearance_mm=clear[j:k].min(1).max() * 1000,
                        fit_mm=1000
                        * np.max(abs(z - z[0] - vz * tt + 4.903325 * tt * (tt + dt))),
                    )
                )
            primary = max(
                events,
                key=lambda e: e["rise_mm"],
                default=dict(
                    start_s=None,
                    flight_ms=0.0,
                    takeoff_m_s=0.0,
                    rise_mm=0.0,
                    clearance_mm=0.0,
                    fit_mm=None,
                ),
            )
            sat = abs(tau[sl]) >= limit - 1.0e-6
            bounds = np.maximum(
                qpos[sl, 7:] - self.bounds[:, 1], self.bounds[:, 0] - qpos[sl, 7:]
            ).max(0)
            angle = tilt[sl] / DEG
            peak = abs(vel[sl]).max()
            finish = end - 1
            bad = []
            if skips[rep]:
                bad.append("skipped")
            if bounds.max() > 0:
                bad.append("angle")
            if other[sl].any():
                bad.append("contact")
            if angle.max() > 10 or angle[-1] >= 2:
                bad.append("tilt")
            if (
                np.linalg.norm(vcom[finish]) > 0.02
                or abs(qvel[finish, 3:]).max() > 0.04
            ):
                bad.append("residual")
            if peak > speed_cap:
                bad.append("speed")
            stable = not bad
            if primary["rise_mm"] < 1.0:
                bad.append("rise")
            if primary["clearance_mm"] < 1.0:
                bad.append("clearance")
            if primary["flight_ms"] < 20.0:
                bad.append("airtime")
            result.append(
                dict(
                    rep=rep + 1,
                    level=levels[rep],
                    stable=stable,
                    success=not bad,
                    reason="+".join(bad),
                    **primary,
                    skipped=skips[rep],
                    other_steps=int(other[sl].sum()),
                    kg=m.body_mass.sum(),
                    max_tilt_deg=angle.max(),
                    end_tilt_deg=angle[-1],
                    initial_m_s=np.linalg.norm(vcom[begin]),
                    end_m_s=np.linalg.norm(vcom[finish]),
                    residual_rad_s=abs(qvel[finish, 3:]).max(),
                    end_x_mm=1000 * (com[finish, 0] - com[begin, 0]),
                    end_y_mm=1000 * (com[finish, 1] - com[begin, 1]),
                    max_rad_s=peak,
                    max_drive_rad_s=np.max(abs(vel[sl]) * (vel[sl] * tau[sl] > 0)),
                    limit_min_Nm=limit.min(),
                    limit_max_Nm=limit.max(),
                    omega0=speed_cap,
                    peak_target_deg_s=du / DEG / 0.02,
                    min_margin_deg=-bounds.max() / DEG,
                    nearest=self.names[bounds.argmax()],
                    peak_ground_N=loads[sl].sum(1).max(),
                    sat_ms=sat.any(1).sum() * 1e3 * dt,
                    left_ankle_ms=sat[:, 4].sum() * 1e3 * dt,
                    right_ankle_ms=sat[:, 14].sum() * 1e3 * dt,
                    work_J=(tau[sl] * vel[sl]).clip(0).sum() * dt,
                )
            )
        return result
