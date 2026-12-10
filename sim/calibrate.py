"""Calibration + validation report.

    python -m sim.calibrate            # checks with the config as it is (~3 min on 16 cores)
    python -m sim.calibrate --search   # also re-run the random calibration search (~2 min more)

Writes sim/out/calibration.json and prints a summary (pasted into RESULTS.md).
"""
from __future__ import annotations

import argparse
import json
import os

import numpy as np
from scipy.stats import spearmanr

from . import core as C
from . import model as M
from .parallel import Pool

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def spin_table(sim):
    rows = []
    for sp, cnt in ((255, 280), (255, 290), (170, 410), (170, 430), (170, 450)):
        cut_deg, fin_deg, cut_cnt, fin_cnt, ms = C.spin_test(sim.P, 0, sp, cnt, 0.0, 0.0, 5.0, 1.0)
        rows.append(dict(pwm=sp, counts=cnt, deg_at_cut=cut_deg, deg_final=fin_deg,
                         counts_final=fin_cnt, spin_ms=ms))
    return rows


def straight_table(sim):
    out = []
    for pwm in (100, 175, 255):
        t1, t95, vf = C.straight_test(sim.P, 0, pwm, 1.0)
        out.append(dict(pwm=pwm, time_1m=t1, time_to_95pct=t95, top_speed=vf))
    return out


def history_eval(pool, n=60, overrides=None):
    H = M.history()
    tasks = [(overrides or {}, fw, list(range(1000, 1000 + n))) for fw in H]
    R = pool.map(tasks)
    rows = []
    for fw, r in zip(H, R):
        d = M.summarize(r)
        ok = r[:, 0] == 0
        d.update(name=fw["name"],
                 out_leg=float(np.median(r[ok, C.R_OUTLEG])) if ok.any() else None,
                 ret_leg=float(np.median(r[ok, C.R_RETLEG])) if ok.any() else None)
        rows.append(d)
    return rows


def search(pool, n_cand=320, seeds=8, rng_seed=8):
    """The random search used to pick the [fitted] values (see RESULTS.md)."""
    H = M.history(); rows = [H[1], H[4], H[6], H[8], H[10]]
    rng = np.random.default_rng(rng_seed)
    cands = []
    for _ in range(n_cand):
        vc = rng.uniform(6.3, 7.7)
        cands.append({"sensor.ahead_mm": float(rng.uniform(19, 25)),
                      "motor.rotor_inertia": float(np.exp(rng.uniform(np.log(0.8e-4), np.log(3.5e-4)))),
                      "chassis.yaw_inertia": float(rng.uniform(0.9e-3, 1.6e-3)),
                      "chassis.caster_mu": float(rng.uniform(0.03, 0.2)),
                      "tire.mu": float(rng.uniform(0.85, 1.2)),
                      "tire.mu_slide_ratio": float(rng.uniform(0.6, 0.95)),
                      "tire.slip_k": float(rng.uniform(0.04, 0.15)),
                      "battery.v_oc_min": float(vc - 0.5), "battery.v_oc_max": float(vc + 0.5),
                      "chassis.cg_behind_axle_mm": float(rng.uniform(8, 28))})
    R = pool.map([(ov, fw, list(range(seeds))) for ov in cands for fw in rows], chunksize=2)
    out = []
    for i, ov in enumerate(cands):
        rs = R[i * 5:(i + 1) * 5]
        succ = [float((r[:, 0] == 0).mean()) for r in rs]
        sim = M.Sim(var=0.0, overrides=ov)
        spin = float(C.spin_test(sim.P, 0, 255, 280, 0.0, 0.0, 5.0, 1.0)[1])
        out.append(dict(ov=ov, succ=succ, spin=spin, score=float(np.mean(succ)) - 0.01 * abs(spin - 180)))
    out.sort(key=lambda d: -d["score"])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--search", action="store_true")
    ap.add_argument("-n", type=int, default=60, help="Monte Carlo runs per history row")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    rep = {}
    nom = M.Sim(var=0.0)
    rep["spin_from_rest"] = spin_table(nom)
    rep["straight"] = straight_table(nom)
    print("Spin (turn180_test from rest, nominal car):")
    for r in rep["spin_from_rest"]:
        print(f"  PWM {r['pwm']} cut at {r['counts']}: {r['deg_at_cut']:.0f} deg at cut -> {r['deg_final']:.0f} deg final"
              f" ({r['counts_final']} counts after coasting), spin {r['spin_ms']:.0f} ms")
    print("Straight line (nominal battery):")
    for r in rep["straight"]:
        print(f"  PWM {r['pwm']}: 1 m in {r['time_1m']:.2f} s, top {r['top_speed']:.2f} m/s, 95 % of top after {r['time_to_95pct']*1000:.0f} ms")

    with Pool() as pool:
        if a.search:
            rep["search_top"] = search(pool)[:15]
        hist = history_eval(pool, a.n)
        rep["history"] = hist
        print(f"\nHistory (real firmware, time-based splits and BAR_ARM, {a.n} runs each):")
        for i, d in enumerate(hist, 1):
            print(f"  {d['name']:24s} success {d['success']:.2f}  mean {d['mean']:.2f} s  std {d['std']:.2f}"
                  f"  out {d['out_leg']}  ret {d['ret_leg']}  fails {d['fails']}")
        idx = np.arange(1, len(hist) + 1)
        means = np.array([d["mean"] for d in hist])
        ok = np.isfinite(means)
        rho, p = spearmanr(idx[ok], means[ok])
        rep["spearman_row_vs_time"] = dict(rho=float(rho), p=float(p))
        no_stash = ok & (idx != 8)
        rho2, p2 = spearmanr(idx[no_stash], means[no_stash])
        rep["spearman_row_vs_time_excl_stash"] = dict(rho=float(rho2), p=float(p2))
        print(f"  Spearman(row index, sim mean time) = {rho:.2f} (p={p:.3f}); without the stash row: {rho2:.2f} (p={p2:.3f})")
        print("  (negative = later rows faster in the sim, as observed on the car)")

        # scale sensitivity for the current firmware
        fw = M.parse_ino()
        sc = {}
        for s in (0.9, 1.0, 1.1):
            r = pool.map([({"track.scale": s}, fw, list(range(2000, 2000 + a.n)))])[0]
            sc[s] = M.summarize(r)
            print(f"  track scale {s}: current firmware success {sc[s]['success']:.2f}, mean {sc[s]['mean']:.2f} s, fails {sc[s]['fails']}")
        rep["scale_sensitivity_current"] = {str(k): v for k, v in sc.items()}

        # false-bar check after the arm times (current firmware): any >= 6-sensor event away from the bars?
        f2 = dict(fw); f2["ARM_MODE"] = 1; f2["ARM_POS_MM"] = 250.0
        r = pool.map([({}, f2, list(range(3000, 3000 + a.n)))])[0]
        ok = r[:, 0] == 0
        risk_out = r[ok, C.R_RISK_OUT_MS]; risk_ret = r[ok, C.R_RISK_RET_MS]
        rep["false_bar"] = dict(
            out_events_per_run=float(r[ok, C.R_RISK_OUT_N].mean()), ret_events_per_run=float(r[ok, C.R_RISK_RET_N].mean()),
            latest_out_ms=float(risk_out.max()) if ok.any() else None, latest_ret_ms=float(risk_ret.max()) if ok.any() else None,
            latest_out_s=float(r[ok, C.R_RISK_OUT_S].max()) if ok.any() else None,
            latest_ret_s=float(r[ok, C.R_RISK_RET_S].max()) if ok.any() else None,
            bar_out_ms=float(np.median(r[ok, C.R_BAR_OUT_MS])) if ok.any() else None,
            bar_ret_ms=float(np.median(r[ok, C.R_BAR_RET_MS])) if ok.any() else None)
        print(f"  6-sensor 'bar' events away from the bars (current fw): {rep['false_bar']}")

    # Folds: how much of T3-T5 the current firmware spends pivoting with the line lost
    sim = M.Sim()
    r, lg = sim.run(fw, 7, log=True)
    fold = (lg[:, C.L_S] > 0.7) & (lg[:, C.L_S] < 1.25) & (lg[:, C.L_SEC] == 0)
    if fold.any():
        lost = lg[fold, C.L_MAXN] < 200
        rep["folds"] = dict(frac_lost=float(lost.mean()), min_speed=float(lg[fold, C.L_V].min()),
                            mean_speed=float(lg[fold, C.L_V].mean()),
                            pivot_frac=float(((lg[fold, C.L_LEFT] * lg[fold, C.L_RIGHT]) < 0).mean()))
        print(f"  T3-T5 folds (outbound, current fw): {rep['folds']}")
    json.dump(rep, open(os.path.join(OUT, "calibration.json"), "w"), indent=1, default=float)
    print("wrote", os.path.join(OUT, "calibration.json"))


if __name__ == "__main__":
    main()
