"""Robustness of the converted (time-based) candidates and the current sketch to the values the
user could only estimate (track scale itself is covered by sim.pick): grey edge width,
mass (parts estimate without bumpers, 0.39 kg), battery (8.4 V NiMH instead of 9.0 V alkaline),
and the other way to fit the real 180 (low rotor inertia, near-coast brake).

    python -m sim.robust            # uses sim/out/convert.json, writes sim/out/robust.json
"""
from __future__ import annotations

import argparse
import json
import os

import numpy as np

from . import model as M
from .convert import run_fw, stats, time_fw
from .ga import OUT
from .parallel import Pool

VARIANTS = {
    "nominal (scale 1.10, 0.43 kg)": {},
    "mass 0.39 kg": {"chassis.mass": 0.39},
    "battery 8.4 V (fresh NiMH)": {"battery.v_oc_min": 8.4, "battery.v_oc_max": 8.4},
    "spin fit alt (J 2.1e-4, brake 0.10)": {"motor.rotor_inertia": 2.1e-4, "motor.brake_strength": 0.10},
    "halo 3 mm / 0.7 (thinner edge)": {"track.halo_mm": 3.0},
    "halo 6 mm / 0.7 (wider edge)": {"track.halo_mm": 6.0},
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=100)
    ap.add_argument("--alts", type=int, default=3)
    a = ap.parse_args()
    conv = json.load(open(os.path.join(OUT, "convert.json")))
    cands = {"current sketch": M.parse_ino()}
    for i, r in enumerate(conv["finalists"][:a.alts]):
        cands[f"finalist {i}"] = time_fw(r["genome"], r["SPLIT_OUT_MS"], r["RET_SPLIT_EARLY_MS"],
                                         r["BAR_ARM_OUT_MS"], r["BAR_ARM_RET_MS"])
    seeds = list(range(700000, 700000 + a.n))
    out = {}
    with Pool() as pool:
        for name, fw in cands.items():
            out[name] = {}
            for vname, ov in VARIANTS.items():
                s = stats(run_fw(pool, fw, seeds, ov))
                out[name][vname] = s
                print(f"{name:16s} {vname:32s} succ {s['success']:.2f}  mean {s['mean']:.2f} s  "
                      f"sd {s['sd']:.2f}  fails {s['fails']}", flush=True)
    json.dump(out, open(os.path.join(OUT, "robust.json"), "w"), indent=1, default=float)
    print("wrote", os.path.join(OUT, "robust.json"))


if __name__ == "__main__":
    main()
