"""Development checks that include repeated actions, without any held-out cases."""

import sys

from assess import Plant
from domain import nominal
from freeze import pack

for k in sys.argv[1:]:
    p = Plant()
    for interp in [False, True]:
        for n, dt in [(3, 0.001), (1, 0.0005)]:
            rows = p.run(nominal(interp=interp), pack(k, p), repeat=n, dt=dt)
            for z in rows:
                print(
                    k,
                    int(interp),
                    n,
                    z["rep"],
                    z["reason"] or "ok",
                    *[
                        round(float(z[j]), 3)
                        for j in [
                            "rise_mm",
                            "clearance_mm",
                            "max_rad_s",
                            "peak_ground_N",
                            "max_tilt_deg",
                            "end_tilt_deg",
                            "end_x_mm",
                            "sat_ms",
                        ]
                    ],
                    flush=True,
                )
