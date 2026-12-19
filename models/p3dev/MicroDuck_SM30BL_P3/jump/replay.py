"""Matched, free-body SM30BL direct-drive jump checks. No hardware I/O."""

import argparse
import csv
import hashlib
import json
import multiprocessing as mp
from pathlib import Path

import mujoco as mj
import numpy as np

D = Path(__file__).resolve().parent
S = D.parent / "simulation"
DEG = np.pi / 180.0
G = 9.80665
RATED = G * 0.10
SPEED = 73 * 2 * np.pi / 60


def read(f):
    return json.loads(f.read_text())


def save(f, v):
    f.write_text(
        json.dumps(
            v,
            indent=2,
            ensure_ascii=False,
            default=lambda v: v.tolist(),
            allow_nan=False,
        )
        + "\n"
    )


def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()


class Probe:
    def __init__(
        self,
        xml,
        dt=0.001,
        ratio=1.0,
        rpm=73.0,
        mu=None,
        settle=0.6,
        bounds=S / "bounds.json",
    ):
        m = self.m = mj.MjModel.from_xml_path(str(xml))
        m.opt.timestep = dt
        assert (m.nq, m.nv, m.nu, m.neq, m.nmocap) == (22, 21, 15, 0, 0) and m.jnt_type[
            0
        ] == mj.mjtJoint.mjJNT_FREE
        assert np.array_equal(m.actuator_trnid[:, 0], np.arange(1, 16))
        if mu is not None:
            m.geom_friction[:, 0] = mu
        self.dt = dt
        self.sub = round(0.02 / dt)
        self.names = [m.actuator(i).name for i in range(15)]
        lim = read(bounds)
        self.lim = np.deg2rad([lim[n] for n in self.names])
        assert np.allclose(m.actuator_forcerange, [-RATED, RATED])
        self.limit = RATED * ratio
        self.noload = rpm * np.pi / 30.0
        self.mu = mu
        d = self.d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, 0)
        mj.mj_forward(m, d)
        self.ground = m.geom("ground").id
        self.support = {
            i: j
            for i in range(m.ngeom)
            for j, s in enumerate(["left", "right"])
            if m.geom(i).name.startswith(s + "_sole_")
        }
        self.mesh = []
        for side in ["left", "right"]:
            g = m.geom("vis_" + side + "_foot").id
            mesh = m.geom_dataid[g]
            a = m.mesh_vertadr[mesh]
            self.mesh.append(
                (g, m.mesh_vert[a : a + m.mesh_vertnum[mesh]].astype(float))
            )
        self.ctrl0 = d.ctrl.copy()
        self.angle0 = d.qpos[7:].copy()
        self.settle = round(settle / dt)
        for _ in range(self.settle):
            self.step()
        mj.mj_forward(m, d)
        mj.mj_subtreeVel(m, d)
        self.up = d.xmat[1].reshape(3, 3)[:, 2].copy()
        self.co = d.subtree_com[1].copy()
        self.residual_speed = np.linalg.norm(d.subtree_linvel[1])
        self.start = np.empty(mj.mj_stateSize(m, mj.mjtState.mjSTATE_INTEGRATION))
        mj.mj_getState(m, d, self.start, mj.mjtState.mjSTATE_INTEGRATION)

    def step(self):
        m, d = self.m, self.d
        v = d.qvel[6:]
        cap = m.actuator_forcerange
        cap[:, 1] = np.minimum(
            self.limit, np.maximum(0.0, 3 * RATED * (1.0 - v / self.noload))
        )
        cap[:, 0] = -np.minimum(
            self.limit, np.maximum(0.0, 3 * RATED * (1.0 + v / self.noload))
        )
        mj.mj_step(m, d)

    def run(
        self,
        offset,
        rate,
        linear=False,
        lag=0,
        n=1,
        freeze=False,
        trace=None,
        tail=1.50,
        exact=True,
    ):
        m, d = self.m, self.d
        dt = self.dt
        sub = self.sub
        mj.mj_setState(m, d, self.start, mj.mjtState.mjSTATE_INTEGRATION)
        offset = np.array(offset).copy()
        if freeze:
            offset[:, 5:10] = 0.0
        demand = offset + self.ctrl0
        assert (
            np.max(abs(np.diff(np.vstack([self.ctrl0, demand, self.ctrl0]), axis=0)))
            <= rate * DEG * 0.02 + 1e-9
        )
        assert (
            np.min(demand - m.actuator_ctrlrange[:, 0]) >= 0
            and np.min(m.actuator_ctrlrange[:, 1] - demand) >= 0
        )
        frames = np.tile(
            np.vstack([demand, np.tile(self.ctrl0, (round(tail / 0.02), 1))]), (n, 1)
        )
        u = np.repeat(frames, sub, axis=0)
        if linear:
            u -= (
                np.repeat(np.diff(np.vstack([self.ctrl0, frames]), axis=0), sub, axis=0)
                * np.tile(np.arange(sub - 1, -1, -1) / sub, len(frames))[:, None]
            )
        if lag:
            alpha = 1.0 - np.exp(-dt / (lag * 0.001))
            buf = self.ctrl0.copy()
            for i in range(len(u)):
                buf += alpha * (u[i] - buf)
                u[i] = buf
        N = len(u)
        t = np.arange(N) * dt
        qpos = np.empty((N, 22))
        qvel = np.empty((N, 21))
        tau = np.empty((N, 15))
        P = np.empty((N, 6))
        tilt = np.empty(N)
        touch = np.zeros(N, dtype=bool)
        clear = np.empty((N, 2))
        forces = np.zeros((N, 2))
        feet = np.zeros((N, 2, 3))
        other = 0
        buf = np.empty(6)
        ids = np.array(list(self.support))
        for i in range(N):
            d.ctrl[:] = u[i]
            qpos[i] = d.qpos
            qvel[i] = d.qvel
            self.step()
            mj.mj_subtreeVel(m, d)
            tau[i] = d.actuator_force
            P[i, :3] = d.subtree_com[1]
            P[i, 3:6] = d.subtree_linvel[1]
            tilt[i] = self.up @ d.xmat[1].reshape(3, 3)[:, 2]
            touch[i] = bool(d.ncon)
            feet[i] = d.site_xpos[1:3]
            if exact:
                for j, (g, v) in enumerate(self.mesh):
                    clear[i, j] = d.geom_xpos[g, 2] + np.min(
                        v @ d.geom_xmat[g].reshape(3, 3)[2]
                    )
                for j, c in enumerate(d.contact):
                    a, b = c.geom
                    k = self.support.get(b if self.ground == a else a)
                    if self.ground not in c.geom or k is None:
                        other += 1
                        continue
                    mj.mj_contactForce(m, d, j, buf)
                    forces[i, k] += max(buf[0], 0.0)
            else:
                clear[i] = np.min(d.geom_xpos[ids, 2] - m.geom_size[ids, 0])
        assert not d.warning.number.any()
        speed = qvel[:, 6:]
        req = (u - qpos[:, 7:]) * m.actuator_gainprm[:, 0] + speed * m.actuator_biasprm[
            :, 2
        ]
        cap = np.minimum(
            self.limit,
            np.maximum(0.0, 3 * RATED * (1.0 - np.sign(req) * speed / self.noload)),
        )
        np.testing.assert_allclose(
            tau, np.sign(req) * np.minimum(cap, np.abs(req)), atol=1e-8
        )
        if trace:
            np.savez_compressed(
                trace,
                t=t,
                qpos=qpos,
                qvel=qvel,
                torque=tau,
                ctrl=u,
                requested=req,
                com=P[:, :3],
                vcom=P[:, 3:],
                clear=clear,
                loads=forces,
                contact=touch,
                tilt=np.arccos(np.clip(tilt, -1, 1)),
                sole=feet,
                actuators=self.names,
            )
        air = (np.min(clear, axis=1) > 0) & ~touch
        events = []
        for j, k in np.flatnonzero(
            np.diff(np.r_[False, air, False].astype(int))
        ).reshape(-1, 2):
            if j == 0 or k >= N or (k - j) * dt < 0.002:
                continue
            stepId = int(j // (len(u) // n))
            z = P[j:k, 2]
            vz = P[j, 5]
            h = (np.max(z) - z[0]) * 1e3
            lift = np.max(np.min(clear[j:k], axis=1)) * 1e3
            timer = np.arange(k - j) * dt
            err = 1e3 * max(abs(z - z[0] - vz * timer + 0.5 * G * timer * (timer + dt)))
            events.append(
                dict(
                    round=stepId + 1,
                    start_s=t[j],
                    flight_ms=1000 * (k - j) * dt,
                    takeoff_m_s=vz,
                    rise_mm=h,
                    clearance_mm=lift,
                    apex_vs_start_mm=1000 * (max(z) - self.co[2]),
                    fit_mm=err,
                )
            )
        defaults = dict(flight_ms=0, takeoff_m_s=0, rise_mm=0, clearance_mm=0)
        primary = [
            max(
                [e for e in events if e["round"] == j + 1],
                key=lambda e: e["rise_mm"],
                default=defaults,
            )
            for j in range(n)
        ]
        sat = np.abs(tau) > self.limit - 1e-6
        angle = np.arccos(np.clip(tilt, -1.0, 1.0)) / DEG
        residual = np.linalg.norm(P[-1, 3:])
        bad = (
            np.maximum(qpos[:, 7:] - self.lim[:, 1], self.lim[:, 0] - qpos[:, 7:]).max(
                0
            )
            / DEG
        )
        peak = max(abs(speed).max(), 0)
        worst = float(max(bad))
        out = dict(
            kg=m.body_mass.sum(),
            initial_v_m_s=self.residual_speed,
            rate_dps=rate,
            peak_target_dps=abs(np.diff(np.vstack([self.ctrl0, demand]), axis=0)).max()
            / DEG
            / 0.02,
            linear=linear,
            lag_ms=lag,
            dt=dt,
            settle_s=self.settle * dt,
            cap_Nm=self.limit,
            no_load_rad_s=self.noload,
            override_mu=self.mu,
            primary=primary,
            events=events,
            max_tilt_deg=angle.max(),
            end_tilt_deg=angle[-1],
            drift_mm=np.linalg.norm(P[:, :2] - self.co[:2], axis=1).max() * 1e3,
            end_mm=(P[-1, :2] - self.co[:2]) * 1e3,
            end_speed_m_s=residual,
            end_joint_speed_rad_s=abs(speed[-1]).max(),
            end_base_rad_s=abs(qvel[-1, 3:6]).max(),
            other_contacts=other,
            peak_rad_s=peak,
            peak_positive_rad_s=np.max(abs(speed)[speed * tau > 0]),
            limit_margin_deg=-worst,
            nearest=self.names[np.argmax(bad)],
            sat_ms=np.any(sat, 1).sum() * dt * 1e3,
            peak_ground_N=forces.sum(1).max(),
            positive_J=(tau * speed).clip(0).sum() * dt,
            axes={
                name: dict(
                    q_deg=np.rad2deg([qpos[:, j + 7].min(), qpos[:, j + 7].max()]),
                    peak_rad_s=np.abs(speed[:, j]).max(),
                    peak_Nm=np.abs(tau[:, j]).max(),
                    requested_peak_Nm=np.abs(req[:, j]).max(),
                    sat_ms=sat[:, j].sum() * dt * 1e3,
                    limited_ms=(np.abs(req[:, j]) > cap[:, j] + 1e-7).sum() * dt * 1e3,
                )
                for j, name in enumerate(self.names)
            },
        )
        out["stable"] = bool(
            worst <= 0
            and not other
            and angle.max() <= 10
            and angle[-1] < 2
            and residual <= 0.02
            and abs(speed[-1]).max() < 0.04
            and abs(qvel[-1, 3:6]).max() < 0.04
            and peak <= self.noload
        )
        return out


# Each variant changes only the fields specified below.  old = earlier P2
# control waveform transferred to this robot's equilibrium command vector.
CASES = {
    "single": ({}, {}),
    "repeat3": ({}, dict(n=3)),
    "half_step": (dict(dt=0.0005), {}),
    "derate10": (dict(ratio=0.9), {}),
    "rpm_low": (dict(rpm=65.7), {}),
    "both_low": (dict(ratio=0.9, rpm=65.7), {}),
    "low_mu": (dict(mu=0.55), {}),
    "filter10": ({}, dict(lag=10)),
    "neutral_head": ({}, dict(freeze=True)),
    "old": ({}, {}),
}


def check(args):
    xml, root, r, style, case = args
    a, b = CASES[case]
    f = read(D / "commands.json")
    engine = Probe(xml, **a, bounds=xml.parent / "bounds.json")
    assert engine.names == f["names"]
    name = f"{r}_{style}"
    seed = ("old" if case == "old" else "") + str(r)
    z = engine.run(
        f[seed],
        r,
        linear=style == "linear",
        **b,
        trace=root / "raw" / (name + ".npz") if case == "single" else None,
    )
    z["case"] = case
    z["usable"] = bool(
        z["stable"]
        and all(
            e["flight_ms"] >= 20 and e["rise_mm"] >= 1 and e["clearance_mm"] >= 1
            for e in z["primary"]
        )
    )
    return name + "_" + case, z


def cli():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", type=Path, default=S / "balance.xml")
    parser.add_argument("--out", type=Path, default=D / "recheck")
    parser.add_argument("--jobs", type=int, choices=range(1, 4), default=1)
    parser.add_argument(
        "--single",
        action="store_true",
        help="Only four main cases with full trajectories.",
    )
    args = parser.parse_args()
    xml = args.xml.resolve()
    root = args.out.resolve()
    (root / "raw").mkdir(parents=True, exist_ok=True)
    f = read(D / "commands.json")
    meta = dict(
        xml_sha256=digest(xml),
        matches_original=digest(xml) == f["file_sha256"],
        commands_sha256=digest(D / "commands.json"),
        bounds_sha256=digest(xml.parent / "bounds.json"),
        mujoco=mj.__version__,
        numpy=np.__version__,
    )
    print(meta, flush=True)
    items = [
        (xml, root, r, style, k)
        for k in CASES
        if k == "single" or not args.single
        for r in [120, 240]
        for style in ["hold", "linear"]
    ]
    summary = []
    cases = {}
    with mp.Pool(args.jobs) as workers:
        for name, z in workers.imap(check, items):
            cases[name] = z
            print(
                name,
                z["stable"],
                z["usable"],
                [
                    (
                        round(float(x["rise_mm"]), 3),
                        round(float(x["clearance_mm"]), 3),
                        round(float(x["flight_ms"]), 1),
                    )
                    for x in z["primary"]
                ],
                flush=True,
            )
            row = dict(
                scenario=name,
                **{
                    k: z[k]
                    for k in [
                        "usable",
                        "stable",
                        "max_tilt_deg",
                        "end_tilt_deg",
                        "end_speed_m_s",
                        "drift_mm",
                        "other_contacts",
                        "peak_rad_s",
                        "limit_margin_deg",
                        "sat_ms",
                        "peak_ground_N",
                        "positive_J",
                        "cap_Nm",
                        "no_load_rad_s",
                    ]
                },
            )
            row["ankle_left_sat_ms"] = z["axes"]["left_ankle"]["sat_ms"]
            row["ankle_right_sat_ms"] = z["axes"]["right_ankle"]["sat_ms"]
            for j, u in enumerate(z["primary"]):
                summary.append(
                    dict(
                        **row,
                        rep=j + 1,
                        **{
                            k: u.get(k, None)
                            for k in [
                                "start_s",
                                "flight_ms",
                                "takeoff_m_s",
                                "rise_mm",
                                "clearance_mm",
                                "apex_vs_start_mm",
                                "fit_mm",
                            ]
                        },
                    )
                )
    save(root / "results.json", dict(meta=meta, cases=cases))
    with (root / "summary.csv").open("w", newline="") as file:
        out = csv.DictWriter(file, fieldnames=summary[0].keys())
        out.writeheader()
        out.writerows(summary)


if __name__ == "__main__":
    cli()
