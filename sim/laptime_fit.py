"""Absolute-time calibration. The only anchor is the user's real round trip with the current
sketch: ~26 s, timed from when the car starts moving (START_DELAY_MS excluded). Battery is
fixed at full charge (no run-to-run voltage variance), per the user.

Grid: track scale x gearbox viscous friction (the speed-dependent loss that sets top speed
without changing stall torque). For each point: current-sketch round trip (successful runs),
success, leg medians (the return leg must stay above BAR_ARM_RET_MS = 12 s, as on the real
car), and the nominal car's 255-PWM top speed and 255/280 spin angle (real: ~180 deg).

    python -m sim.laptime_fit        # writes sim/out/laptime_fit.json
"""
from __future__ import annotations

import json
import os

import numpy as np

from . import core as C
from . import model as M
from .ga import OUT
from .parallel import Pool

SCALES = [1.0, 1.1, 1.2]
VISC = [4.0e-4, 1.0e-3, 1.6e-3, 2.4e-3]
N = 60
TARGET = 26.0


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--scales", type=float, nargs="+", default=SCALES)
    ap.add_argument("--visc", type=float, nargs="+", default=VISC)
    ap.add_argument("--out", default="laptime_fit.json")
    a = ap.parse_args()
    fw = M.parse_ino()
    seeds = list(range(900000, 900000 + N))
    chunks = [seeds[i:i + 20] for i in range(0, N, 20)]
    grid = [(sc, vi) for sc in a.scales for vi in a.visc]
    tasks, keys = [], []
    for sc, vi in grid:
        ov = {"track.scale": sc, "motor.viscous_Nms": vi}
        for ch in chunks:
            tasks.append((ov, fw, ch)); keys.append((sc, vi))
    with Pool() as pool:
        R = pool.map(tasks)
    acc = {}
    for k, r in zip(keys, R):
        acc.setdefault(k, []).append(r)
    out = []
    print(f"{'scale':>5} {'visc':>8} | {'round trip':>10} {'succ':>5} | out / ret leg   | top 255  spin 255/280")
    for sc, vi in grid:
        Rr = np.vstack(acc[(sc, vi)])
        ok = Rr[:, 0] == 0
        nom = M.Sim(var=0, overrides={"track.scale": sc, "motor.viscous_Nms": vi})
        _, _, vtop = C.straight_test(nom.P, 0, 255, 1.0)
        _, spin, _, _, _ = C.spin_test(nom.P, 0, 255, 280, 0.0, 0.0, 5.0, 1.0)
        row = dict(scale=sc, viscous=vi, success=float(ok.mean()),
                   mean=float(Rr[ok, C.R_TOTAL].mean()) if ok.any() else float("nan"),
                   out_leg=float(np.median(Rr[ok, C.R_OUTLEG])) if ok.any() else float("nan"),
                   ret_leg=float(np.median(Rr[ok, C.R_RETLEG])) if ok.any() else float("nan"),
                   fails=M.summarize(Rr)["fails"], top_speed=float(vtop), spin_deg=float(spin))
        print(f"{sc:5.2f} {vi:8.1e} | {row['mean']:8.2f} s {row['success']:5.2f} | "
              f"{row['out_leg']/1000:5.2f} / {row['ret_leg']/1000:5.2f} s | {vtop:4.2f} m/s  {spin:5.0f} deg  "
              f"{row['fails']}", flush=True)
        out.append(row)
    json.dump(out, open(os.path.join(OUT, a.out), "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
