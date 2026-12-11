"""Graphs for the final report (Question 3).

    python -m sim.report_plots            # from the repo root, ~30 s

1. out/report_ga_progress.png   best round trip found vs. GA generation, against the
   hand-tuned sketch, with a second axis for the equivalent on-track testing time.
2. out/report_speed_profile.png  mean outbound speed along the track (hand-tuned vs GA best),
   and where along the track the time is saved.
3. out/report_param_evolution.png  the GA's best baseSpeed / penaltyCoef / kp / kd per
   generation for each section, against the hand-tuned values.
"""
from __future__ import annotations

import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from . import core as C
from . import model as M
from .convert import time_fw
from .ga import GENES, OUT

SEC_PER_TRACK_RUN = 20.0          # same lower bound as the report text


def ga_progress():
    ga = json.load(open(os.path.join(OUT, "ga.json")))
    h = ga["history"]
    st = ga["settings"]
    runs_per_gen = st["pop"] * st["n_runs"]
    gen = np.array([d["gen"] for d in h])
    mean = np.array([d["best_mean"] for d in h])
    sd = np.array([d["best_sd"] for d in h])
    hand = ga["current_fw_position_armed"]["mean"]

    fig, ax = plt.subplots(figsize=(8, 4.2))
    ax.fill_between(gen, mean - sd, mean + sd, color="C0", alpha=0.18, lw=0, label="±1 std. dev. (run-to-run spread)")
    ax.plot(gen, mean, color="C0", lw=2, label="best parameter set found so far")
    ax.axhline(hand, color="C3", ls="--", lw=1.6, label=f"our hand-tuned setting ({hand:.1f} s)")
    ax.annotate(f"{mean[-1]:.1f} s", (gen[-1], mean[-1]), xytext=(-5, -16), textcoords="offset points",
                ha="right", color="C0", fontsize=10, fontweight="bold")
    ax.set_xlabel("GA generation (96 parameter sets x 20 simulated runs each)")
    ax.set_ylabel("simulated round-trip time [s]")
    ax.set_xlim(0, gen[-1]); ax.grid(alpha=0.3)
    ax.legend(loc="upper right", fontsize=9)

    days = lambda g: g * runs_per_gen * SEC_PER_TRACK_RUN / 86400
    top = ax.secondary_xaxis("top", functions=(days, lambda d: d * 86400 / (runs_per_gen * SEC_PER_TRACK_RUN)))
    top.set_xlabel(f"equivalent on-track testing time [days] at {SEC_PER_TRACK_RUN:.0f} s per run")
    fig.suptitle("Simulated round-trip time: GA search vs. hand tuning", fontsize=12, fontweight="bold", y=1.04)
    fn = os.path.join(OUT, "report_ga_progress.png")
    fig.savefig(fn, dpi=200, bbox_inches="tight"); plt.close(fig)
    return fn


TURNS = {"T1": 152, "T2": 500, "T3": 785, "T4": 1025, "T5": 1216, "T6": 2243, "T7": 2584, "T8": 2760,
         "T9": 2850, "T10": 2981, "T11": 3120, "T12": 3282, "T13": 3362, "T14": 3424, "T15": 3881, "T16": 4100}
SEC_NAMES = ("HALF1", "HALF2", "RET_HALF1")
SEC_COLS = ("#1f5fff", "#e02020", "#ff8c00")   # HALF1 blue, HALF2 red, RET_HALF1 orange


def winner_fw():
    cv = json.load(open(os.path.join(OUT, "convert.json")))
    pk = os.path.join(OUT, "pick.json")
    best = cv["finalists"][json.load(open(pk))["winner"] if os.path.exists(pk) else 0]
    return time_fw(np.array(best["genome"]), best["SPLIT_OUT_MS"], best["RET_SPLIT_EARLY_MS"],
                   best["BAR_ARM_OUT_MS"], best["BAR_ARM_RET_MS"])


def mean_profile(sim, fw, grid, n=20):
    """Mean outbound speed and elapsed time on an arc-length grid, over n successful runs."""
    V, T = [], []
    for seed in range(1000, 1400):
        r, lg = sim.run(fw, seed, log=True)
        if r[C.R_STATUS] != 0:
            continue
        m = np.isin(lg[:, C.L_SEC], (0, 1))
        s = np.maximum.accumulate(lg[m, C.L_S]); t = lg[m, C.L_T]
        s, k = np.unique(s, return_index=True)
        V.append(np.interp(grid, s, lg[m, C.L_V][k])); T.append(np.interp(grid, s, t[k] - t[0]))
        if len(V) == n:
            break
    return np.mean(V, 0), np.mean(T, 0)


def speed_profile():
    sim = M.Sim()
    L = sim.L
    grid = np.linspace(0, L * 0.995, 1500)
    v_h, t_h = mean_profile(sim, M.parse_ino(), grid)
    v_w, t_w = mean_profile(sim, winner_fw(), grid)
    saved = t_h - t_w

    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(10, 5.6), sharex=True, gridspec_kw=dict(height_ratios=[2.2, 1]))
    ax.fill_between(grid, v_h, v_w, where=v_w > v_h, color="C2", alpha=0.25, lw=0, label="GA set faster")
    ax.plot(grid, v_h, color="C3", lw=1.3, label="hand-tuned")
    ax.plot(grid, v_w, color="C0", lw=1.3, label="GA best set")
    ax.set_ylabel("speed [m/s]"); ax.set_ylim(0, 0.95)
    ax.legend(loc="lower left", bbox_to_anchor=(0.32, 0.03), fontsize=9)
    sc = sim.cfg["track"]["scale"]
    for a in (ax, ax2):
        for k, s in TURNS.items():
            a.axvline(s * sc / 1000, color="0.85", lw=0.6, zorder=0)
    for k, s in TURNS.items():
        if k != "T13":   # T12-T14 are too close to label all three
            ax.text(s * sc / 1000, 0.9, k, fontsize=7, ha="center", color="0.4")
    ax2.plot(grid, saved, color="C2", lw=2)
    ax2.fill_between(grid, 0, saved, color="C2", alpha=0.15, lw=0)
    ax2.set_ylabel("time saved [s]"); ax2.set_xlabel("distance along the track from the START bar [m]")
    ax2.annotate(f"{saved[-1]:.1f} s", (grid[-1], saved[-1]), xytext=(-4, -14), textcoords="offset points",
                 ha="right", color="C2", fontweight="bold")
    ax2.set_ylim(0, saved.max() * 1.25); ax2.set_xlim(0, grid[-1])
    for a in (ax, ax2):
        a.grid(axis="y", alpha=0.3)
    fn = os.path.join(OUT, "report_speed_profile.png")
    fig.savefig(fn, dpi=200, bbox_inches="tight"); plt.close(fig)
    return fn, dict(saved_out=float(saved[-1]), out_hand=float(t_h[-1]), out_ga=float(t_w[-1]))


def param_evolution():
    ga = json.load(open(os.path.join(OUT, "ga.json")))
    h = ga["history"]
    gen = np.array([d["gen"] for d in h])
    G = np.array([d["best_genome"] for d in h])
    fw0 = M.parse_ino()
    fw_w = winner_fw()   # final pick (out/pick.json), the set recommended for the car
    # p = index inside a section's (baseSpeed, penaltyCoef, kp, kd)
    panels = (("baseSpeed (PWM)", 0), ("penaltyCoef", 1), ("kp", 2), ("kd", 3))
    val = lambda arr, p: arr[p]
    fig, axs = plt.subplots(2, 2, figsize=(10, 5.8), sharex=True)
    for k, (ax, (lab, p)) in enumerate(zip(axs.flat, panels)):
        for s, (name, col) in enumerate(zip(SEC_NAMES, SEC_COLS)):
            ax.plot(gen, [val(g[4 * s:4 * s + 4], p) for g in G], color=col, lw=1.5, label=f"{name} (GA)")
            ax.axhline(val(fw0[name], p), color=col, lw=1.1, ls="--", alpha=0.8, label=f"{name} (hand-tuned)")
            ax.plot(gen[-1] + 2.5 + 2.5 * s, val(fw_w[name], p), "o", color=col, ms=7, mec="k", mew=0.8,
                    clip_on=False, zorder=5)   # side by side so equal values stay visible
        lo, hi = GENES[p][1], GENES[p][2]
        pad = 0.04 * (hi - lo)
        if p == 0:
            lo = 175   # zoomed in: nothing below 175 (GA search range starts at 100)
            ax.axhline(255, color="k", lw=0.8, ls=":")
            ax.text(gen[-1] - 1, 250, "255 = max motor command", fontsize=7, color="0.3", va="top", ha="right")
        ax.set_ylim(lo - pad, hi + pad)
        ax.set_ylabel(lab)
        if k >= 2:
            ax.set_xlabel("GA generation")
        ax.grid(alpha=0.3)
    axs[0, 0].set_xlim(0, gen[-1] + 10)
    for ax in axs.flat:
        ax.axvline(gen[-1], color="0.6", lw=0.8)
    hd, lb = axs[0, 0].get_legend_handles_labels()
    # legend fills column by column: HALF1 column also holds the dot entry
    hd.insert(2, plt.Line2D([], [], ls="", marker="o", color="0.6", mec="k", ms=7))
    lb.insert(2, "best GA car (one dot per section)")
    fig.legend(hd, lb, loc="upper center", ncol=3, fontsize=8.5, bbox_to_anchor=(0.5, 0.0))
    fig.suptitle("How the tuning parameters evolved during the simulated GA search", fontsize=12, fontweight="bold")
    fig.tight_layout()
    fn = os.path.join(OUT, "report_param_evolution.png")
    fig.savefig(fn, dpi=200, bbox_inches="tight"); plt.close(fig)
    return fn


def main():
    print("wrote", ga_progress())
    fn, info = speed_profile()
    print("wrote", fn); print(json.dumps(info, indent=1))
    print("wrote", param_evolution())


if __name__ == "__main__":
    main()
