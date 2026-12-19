import json
import multiprocessing as mp
import sys

from assess import Plant
from domain import OLD, WORK, domains, nominal
from freeze import pack
from refine import hard


def panel2():
    return [
        nominal(),
        nominal(interp=True),
        nominal(torque=0.90),
        nominal(torque=0.90, interp=True),
        nominal(lag=10),
        nominal(torque=0.84),
        nominal(torque=0.84, interp=True),
        *hard()[3:],
        *domains(18, 19681),
    ]


def init():
    global p
    p = Plant()


def evaluate(t):
    k, i, a = t
    offset = (
        pack(k, p)
        if k != "old"
        else json.loads((OLD / "commands.json").read_text())["120"]
    )
    z = p.run(a, offset)[0]
    z.update(model=k, case=i)
    return z


if __name__ == "__main__":
    import csv

    name = sys.argv[1]
    with mp.Pool(int(sys.argv[2]), initializer=init) as pool:
        rows = []
        for z in pool.imap(
            evaluate, [(k, i, a) for k in sys.argv[3:] for i, a in enumerate(panel2())]
        ):
            rows.append(z)
            print(
                z["model"],
                z["case"],
                z["reason"] or "ok",
                *[
                    round(float(z[k]), 2)
                    for k in [
                        "rise_mm",
                        "clearance_mm",
                        "max_rad_s",
                        "sat_ms",
                        "max_tilt_deg",
                        "end_tilt_deg",
                        "peak_ground_N",
                        "end_x_mm",
                    ]
                ],
                flush=True,
            )
        with (WORK / (name + ".csv")).open("w") as f:
            out = csv.DictWriter(f, fieldnames=rows[0])
            out.writeheader()
            out.writerows(rows)
