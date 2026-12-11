"""Refit of the car dynamics after the array position was measured (22 mm ahead of the
axle, was a fitted 41 mm). Random search over the parameters the T3-T5 folds, the straight-
line wobble and the turnaround depend on, with the array, the thin grey edge, the track scale
and the gearbox viscous loss held fixed (time is refit afterwards by sim.laptime_fit).

Score per candidate:
  success of the current sketch (24 seeds) and of history rows 7 and 9 (8 seeds each, both
  worked on the car), minus 0.01 per degree of spin error against the two real 180s
  (turn180_test 255 / 290 from rest = 182 deg, track spin 50 ms brake + 255 / 280 = ~178),
  minus 0.01 per second the current sketch is away from 26 s.

    python -m sim.refit [--n 320] [--out refit.json]      # pass 1, ~10 min on 16 cores
    python -m sim.refit --local --tw 0.05 --out refit_local.json   # pass 2 around config.toml
"""
from __future__ import annotations

import argparse
import json
import os

import numpy as np

from . import core as C
from . import model as M
from .ga import OUT
from .parallel import Pool


def spins(ov):
    s = M.Sim(var=0.0, overrides=ov)
    a = C.spin_test(s.P, 0, 255, 290, 0.0, 0.0, 5.0, 1.5)[1]
    b = C.spin_test(s.P, 0, 255, 280, 0.73, 0.05, 5000.0, 1.5)[1]
    return float(a), float(b)


def sample(rng):
    return {"motor.rotor_inertia": float(np.exp(rng.uniform(np.log(0.4e-4), np.log(4.5e-4)))),
            "motor.brake_strength": float(np.exp(rng.uniform(np.log(0.02), np.log(1.0)))),
            "chassis.yaw_inertia": float(rng.uniform(0.9e-3, 1.7e-3)),
            "chassis.cg_behind_axle_mm": float(rng.uniform(5, 28)),
            "chassis.caster_mu": float(rng.uniform(0.03, 0.2)),
            "tire.mu": float(rng.uniform(0.85, 1.2)),
            "tire.slip_k": float(rng.uniform(0.04, 0.15)),
            "tire.mu_slide_ratio": float(rng.uniform(0.6, 0.95))}


KEYS = ["motor.rotor_inertia", "motor.brake_strength", "chassis.yaw_inertia", "chassis.cg_behind_axle_mm",
        "chassis.caster_mu", "tire.mu", "tire.slip_k", "tire.mu_slide_ratio", "motor.viscous_Nms",
        "motor.coulomb_Nm", "chassis.rolling_resist"]


def sample_local(rng, cfg, rel=0.25):
    """Pass 2: log-normal steps around the values in config.toml (incl. the gearbox losses)."""
    ov = {}
    for k in KEYS:
        sec, key = k.split(".")
        v = cfg[sec][key] * float(np.exp(rng.normal(0, rel)))
        if k == "tire.mu_slide_ratio":
            v = min(v, 0.97)
        ov[k] = float(v)
    return ov


def evaluate(pool, cands, n_cur=24, n_hist=8, seed0=910000, tw=0.01):
    H = M.history()
    fws = [(M.parse_ino(), n_cur), (H[6], n_hist), (H[8], n_hist)]
    tasks, keys = [], []
    for i, ov in enumerate(cands):
        for j, (fw, n) in enumerate(fws):
            seeds = list(range(seed0, seed0 + n))
            for k in range(0, n, 8):
                tasks.append((ov, fw, seeds[k:k + 8])); keys.append((i, j))
    R = pool.map(tasks, chunksize=2)
    acc = {}
    for key, r in zip(keys, R):
        acc.setdefault(key, []).append(r)
    out = []
    for i, ov in enumerate(cands):
        rs = [np.vstack(acc[(i, j)]) for j in range(len(fws))]
        succ = [float((r[:, 0] == 0).mean()) for r in rs]
        ok = rs[0][:, 0] == 0
        mean = float(rs[0][ok, C.R_TOTAL].mean()) if ok.any() else 60.0
        s1, s2 = spins(ov)
        score = (0.6 * succ[0] + 0.2 * succ[1] + 0.2 * succ[2]
                 - 0.01 * (abs(s1 - 182) + abs(s2 - 178)) / 2 - tw * abs(mean - 26.0))
        fails = M.summarize(rs[0])["fails"]
        out.append(dict(ov=ov, succ=succ, mean=mean, spin_rest_290=s1, spin_track_280=s2,
                        fails=fails, score=float(score)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=320)
    ap.add_argument("--seed", type=int, default=22)
    ap.add_argument("--out", default="refit.json")
    ap.add_argument("--local", action="store_true", help="pass 2: sample around config.toml, gearbox losses too")
    ap.add_argument("--tw", type=float, default=0.01, help="score penalty per second away from 26 s")
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    if a.local:
        cfg = M.load_config()
        cands = [{}] + [sample_local(rng, cfg) for _ in range(a.n)]
    else:
        cands = [{}] + [sample(rng) for _ in range(a.n)]
    with Pool() as pool:
        res = evaluate(pool, cands, tw=a.tw)
    res.sort(key=lambda d: -d["score"])
    for d in res[:20]:
        print(f"{d['score']:6.3f} succ {d['succ']} mean {d['mean']:5.2f} spins {d['spin_rest_290']:5.0f}/"
              f"{d['spin_track_280']:4.0f} {d['fails']} {json.dumps({k.split('.')[-1]: float(f'{v:.3g}') for k, v in d['ov'].items()})}")
    json.dump(res, open(os.path.join(OUT, a.out), "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
