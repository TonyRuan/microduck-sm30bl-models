"""Optional local CMA-ES search, followed by full-model checks. Does not alter released commands."""

import argparse
import xml.etree.ElementTree as et
from pathlib import Path

import cma
import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from replay import Probe, read, save

D = Path(__file__).resolve().parent
S = D.parent / "simulation"
DEG = np.pi / 180


class Engine:
    def __init__(self, xml=S / "balance.xml", rate=120):
        self.rate = rate
        tree = et.parse(xml)
        root = tree.getroot()
        root.remove(root.find("contact"))
        root.remove(root.find("sensor"))
        for e in root.findall("asset"):
            root.remove(e)
        for b in root.findall(".//body"):
            for g in b.findall("geom"):
                if g.get("class") != "sole_contact":
                    b.remove(g)
        g = root.find('.//geom[@name="ground"]')
        g.attrib.pop("material", None)
        sensor = et.SubElement(root, "sensor")
        for k in ["subtreecom", "subtreelinvel"]:
            et.SubElement(sensor, k, body="torso")
        et.SubElement(sensor, "framezaxis", objtype="xbody", objname="torso")
        for s in ["left", "right"]:
            g = root.findall('.//geom[@class="sole_contact"]')
            z = [v for v in g if v.get("name").startswith(s)]
            for i in range(len(z)):
                et.SubElement(
                    sensor, "framepos", objtype="geom", objname=z[i].get("name")
                )
        self.m = m = mj.MjModel.from_xml_string(et.tostring(root, encoding="unicode"))
        d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, 0)
        mj.mj_step(m, d, nstep=600)
        self.u = d.ctrl.copy()
        self.origin = d.subtree_com[1].copy()
        self.up = d.xmat[1].reshape(3, 3)[:, 2]
        self.key = m.key_qpos[0, 7:].copy()
        self.bounds = np.deg2rad(
            [
                read(Path(xml).parent / "bounds.json")[m.actuator(i).name]
                for i in range(15)
            ]
        )
        self.state = np.zeros(mj.mj_stateSize(m, mj.mjtState.mjSTATE_FULLPHYSICS))
        mj.mj_getState(m, d, self.state, mj.mjtState.mjSTATE_FULLPHYSICS)
        self.warm = d.qacc_warmstart.copy()
        self.data = mj.MjData(m)
        self.low = self.bounds[:, 0] - self.key
        self.high = self.bounds[:, 1] - self.key
        self.maxdu = rate * 0.02 * DEG

    def act(self, x, cutoff=33):
        N = len(x)
        # 6 active direction pairs: hip roll, hip pitch, knee, ankle, neck, head
        samples = np.array(
            [-1, 2, 5, 7, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 21, 24, 27, 34]
        )
        x = x.reshape(N, len(samples) - 2, 6)
        ext = np.zeros((N, len(samples), 6))
        ext[:, 1:-1] = x
        grid = np.arange(cutoff)
        idx = np.minimum(np.searchsorted(samples, grid, side="right"), len(samples) - 1)
        f = np.minimum(
            1.0, (grid - samples[idx - 1]) / (samples[idx] - samples[idx - 1])
        )[None, :, None]
        v = (
            (ext[:, idx - 1] * (1 - f) + ext[:, idx] * f)
            * np.array([1.4, 5.0, 7.0, 5.0, 6.0, 6.0])
            * DEG
        )
        z = np.zeros((N, cutoff, 15))
        z[:, :, 1:7] = v
        z[:, :, 11:15] = -v[:, :, :4]
        z = np.clip(z, self.low, self.high)
        prev = np.zeros((N, 15))
        for i in range(cutoff):
            prev = z[:, i] = prev + np.clip(z[:, i] - prev, -self.maxdu, self.maxdu)
        return self.u + z

    def evaluate(self, u, linear=False, strict=0.0):
        n = len(u)
        m = self.m
        ii = np.arange(n)
        inp = np.repeat(u, 20, axis=1)
        if linear:
            dv = np.diff(u, axis=1, prepend=np.broadcast_to(self.u, (n, 1, 15)))
            inp -= (
                np.repeat(dv, 20, axis=1)
                * np.tile(np.arange(19, -1, -1) * 0.05, u.shape[1])[None, :, None]
            )
        q, s = rollout(m, self.data, self.state, inp, initial_warmstart=self.warm)
        mot = q[:, :, 8:23]
        vel = q[:, :, 29:44]
        tau = (
            inp
            - np.concatenate(
                [np.broadcast_to(self.key, (n, 1, 15)), mot[:, :-1]], axis=1
            )
        ) * m.actuator_gainprm[:, 0] - np.concatenate(
            [np.zeros((n, 1, 15)), vel[:, :-1]], axis=1
        ) * (-m.actuator_biasprm[:, 2])
        over = np.max(
            np.maximum(mot - self.bounds[:, 1], self.bounds[:, 0] - mot), axis=(1, 2)
        )
        speed = np.max(abs(vel), axis=(1, 2))
        drive = np.max(abs(vel) * (tau * vel > 0), axis=(1, 2))
        lift = np.min(s[:, :, 11::3], axis=2) * 1e3 - 0.25
        xy = np.linalg.norm(s[:, :, :2] - self.origin[:2], axis=2) * 1000
        tilt = np.linalg.norm(s[:, :, 6:9] - self.up, axis=2)
        vz = s[:, :, 5]
        dh = np.max(vz, axis=1)
        air = lift > 0.005
        B, J = np.where(np.diff(np.pad(air, ((0, 0), (1, 1))).astype(int)) == 1)
        _, E = np.where(np.diff(np.pad(air, ((0, 0), (1, 1))).astype(int)) == -1)
        win = np.arange(83)
        idx = np.minimum(J[:, None] + win, u.shape[1] * 20 - 1)
        mask = idx < E[:, None]
        dur = E - J
        z = s[:, :, 2]
        rise = np.max(1000 * (z[B[:, None], idx] - z[B, J][:, None]) * mask, axis=1)
        clear = (lift[B[:, None], idx] * mask).max(1)
        vals = (
            10 * rise
            + 4.4 * np.minimum(clear, 8)
            + 0.12 * np.minimum(dur, 85)
            + 24 * vz[B, J]
        )
        vals *= np.minimum(1.0, dur / 26.0) * np.minimum(1.0, clear / 0.45)
        best = np.zeros(n)
        np.maximum.at(best, B, vals)
        h = np.max(lift, axis=1)
        punch = np.max(vz * np.clip(lift / 0.05, 0, 1), axis=1)
        seconds = np.sum(air, axis=1) * 0.001
        quality = best + 2 * dh + 3 * punch
        quality -= 0.03 * np.any(np.abs(tau) > 0.96, axis=2).sum(1)
        quality -= 1.5 * np.maximum(abs(tau).max((1, 2)) - 1.3, 0.0)
        quality -= 0.01 * np.any(np.abs(tau[:, :, [4, 14]]) > 0.96, axis=2).sum(1)
        quality -= (130 + 150 * strict) * np.maximum(0, tilt.max(1) - 0.105) + (
            230 + 250 * strict
        ) * np.maximum(0, tilt[:, -1] - 0.026)
        quality -= (
            (10 + 15 * strict) * np.linalg.norm(s[:, -1, 3:6], axis=1)
            + (0.10 + 0.05 * strict) * xy.max(1)
            + (0.03 + 0.06 * strict) * xy[:, -1]
        )
        quality -= (
            (240 + 1800 * strict) * np.maximum(0, over + 0.0005)
            + (10 + 18 * strict) * np.maximum(0, speed - 6.35)
            + (5 + 10 * strict) * np.maximum(0, drive - 4.50)
        )
        return np.array(
            [
                quality,
                punch,
                h,
                seconds,
                dh,
                np.rad2deg(over),
                np.rad2deg(tilt.max(1)),
                np.rad2deg(tilt[:, -1]),
                speed,
                drive,
                xy[:, -1],
            ]
        ).T


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--xml", type=Path, default=S / "balance.xml")
    p.add_argument("--rate", type=int, choices=[120, 240], default=120)
    p.add_argument("--generations", type=int, default=0)
    p.add_argument("--out", type=Path, default=D / "experiment")
    a = p.parse_args()
    e = Engine(a.xml, a.rate)
    params = read(D / "seeds.json")[str(a.rate)]
    x = np.asarray(params["x"])
    # Exact delivered commands include a tiny trim carried over between XML revisions.
    u = e.act(x[None, :], 48)[0] - e.u + params["bias"]
    original = read(D / "commands.json")[str(a.rate)]
    np.testing.assert_allclose(u, original, atol=1e-12, rtol=0.0)
    print("Reproduced 48 x 15 reference offsets (rad).")
    if a.generations == 0:
        return
    es = cma.CMAEvolutionStrategy(x, 0.04, dict(popsize=17, seed=4251, verbose=-9))
    best = -np.inf
    for j in range(a.generations):
        pop = es.ask()
        if j == 0:
            pop[0] = x
        wave = e.act(np.array(pop))
        hold = e.evaluate(wave, False, 1.0)[:, 0]
        interp = e.evaluate(wave, True, 1.0)[:, 0]
        val = 0.15 * (hold + interp) + 0.70 * np.minimum(hold, interp)
        if a.rate == 120:
            f = e.m.actuator_forcerange
            f[:] = [-0.8825985, 0.8825985]
            low = e.evaluate(wave, True, 1.0)[:, 0]
            f[:] = [-0.980665, 0.980665]
            val = 0.63 * val + 0.37 * low
        es.tell(pop, -val)
        if np.max(val) > best:
            best = float(np.max(val))
            x = pop[np.argmax(val)]
            print(j, best, flush=True)
    # The fast search objective uses sole contact samples only. All results
    # below come from the full XML with speed-dependent torque limits.
    offset = e.act(np.array([x]), 48)[0] - e.u
    engine = Probe(a.xml, bounds=a.xml.parent / "bounds.json")
    a.out.mkdir(exist_ok=True, parents=True)
    out = dict(rate=a.rate, x=x, offset=offset, score=best)
    for linear, mode in [(False, "hold"), (True, "linear")]:
        out[mode] = engine.run(
            offset, a.rate, linear=linear, trace=a.out / (mode + ".npz")
        )
        print(mode, out[mode]["stable"], out[mode]["primary"])
    save(a.out / "candidate.json", out)


if __name__ == "__main__":
    main()
