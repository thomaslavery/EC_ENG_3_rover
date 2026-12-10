"""Plots: path by section (RGB LED colors), speed vs arc length, error vs time, GA convergence.

    python -m sim.plots          # needs sim/out/ga.json and sim/out/convert.json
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
from .ga import OUT

# RGB LED colors: out HALF1 blue, out HALF2 red, spin white, return HALF2 yellow, return RET_HALF1 cyan
SEC_COL = {0: "#1f5fff", 1: "#ff2020", 2: "#ffffff", 3: "#ffd800", 4: "#00e5ff"}
SEC_NAME = {0: "out HALF1 (blue)", 1: "out HALF2 (red)", 2: "spin (white)", 3: "return HALF2 (yellow)", 4: "return RET_HALF1 (cyan)"}
TURNS = {"T1": 152, "T2": 500, "T3": 785, "T4": 1025, "T5": 1216, "T6": 2243, "T7": 2584, "T8": 2760,
         "T9": 2850, "T10": 2981, "T11": 3120, "T12": 3282, "T13": 3362, "T14": 3424, "T15": 3881, "T16": 4100}


def track_axes(sim, ax, dark=True):
    g = sim.gmap.astype(float)
    H = sim.info["H_mm"]; res = 0.5
    img = 255 - g if dark else g
    ax.imshow(img, cmap="gray", extent=[0, g.shape[1] * res, H - g.shape[0] * res, H], vmin=0, vmax=400 if dark else 255)
    ax.set_aspect("equal"); ax.set_xlabel("x [mm]"); ax.set_ylabel("y [mm]")


def path_plot(sim, lg, title, fn):
    fig, ax = plt.subplots(figsize=(7, 15))
    track_axes(sim, ax)
    sc = sim.cfg["track"]["scale"]   # world metres -> page mm
    X = lg[:, C.L_X] * 1000 / sc; Y = lg[:, C.L_Y] * 1000 / sc; S = lg[:, C.L_SEC].astype(int)
    for s in range(5):
        m = S == s
        if m.any():
            ax.scatter(X[m], Y[m], s=1.2, c=SEC_COL[s], label=SEC_NAME[s], linewidths=0)
    c = sim.center
    for k, s in TURNS.items():
        if s < len(c):
            ax.annotate(k, c[s], color="w", fontsize=8, xytext=(6, 6), textcoords="offset points")
    ax.set_title(title, fontsize=10)
    leg = ax.legend(loc="lower right", fontsize=8, markerscale=8, facecolor="#333", labelcolor="w")
    fig.savefig(fn, dpi=110, bbox_inches="tight"); plt.close(fig)


def main():
    os.makedirs(OUT, exist_ok=True)
    ga = json.load(open(os.path.join(OUT, "ga.json")))
    cv = json.load(open(os.path.join(OUT, "convert.json")))
    sim = M.Sim()
    pk = os.path.join(OUT, "pick.json")   # scale-robust pick from sim.pick, if it has been run
    best = cv["finalists"][json.load(open(pk))["winner"] if os.path.exists(pk) else 0]
    g = np.array(best["genome"])
    fw_best = time_fw(g, best["SPLIT_OUT_MS"], best["RET_SPLIT_EARLY_MS"], best["BAR_ARM_OUT_MS"], best["BAR_ARM_RET_MS"])
    fw_cur = M.parse_ino()
    logs = {}
    for name, fw in (("winner", fw_best), ("current", fw_cur)):
        for seed in range(40, 80):
            r, lg = sim.run(fw, seed, log=True)
            if r[0] == 0:
                logs[name] = (r, lg); break
    # 1. path
    for name, (r, lg) in logs.items():
        path_plot(sim, lg, f"{name}: round trip {r[C.R_TOTAL]:.2f} s (one Monte Carlo run)",
                  os.path.join(OUT, f"path_{name}.png"))
    # 2. speed vs arc length
    fig, axs = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    for name, ls in (("current", "-"), ("winner", "-")):
        if name not in logs: continue
        lg = logs[name][1]
        for ax, secs, lab in ((axs[0], (0, 1), "outbound"), (axs[1], (3, 4), "return")):
            m = np.isin(lg[:, C.L_SEC], secs)
            ax.plot(lg[m, C.L_S], lg[m, C.L_V], ls, lw=0.9, label=name, alpha=0.9 if name == "winner" else 0.6)
            ax.set_ylabel(f"{lab} speed [m/s]")
    for ax in axs:
        for k, s in TURNS.items():
            sw = s * sim.cfg["track"]["scale"] / 1000   # page mm -> world m
            ax.axvline(sw, color="0.85", lw=0.6); ax.text(sw, ax.get_ylim()[1] * 0.95, k, fontsize=7, ha="center")
        ax.legend(fontsize=8)
    axs[1].set_xlabel("arc length from the START bar [m]")
    fig.savefig(os.path.join(OUT, "speed_vs_s.png"), dpi=110, bbox_inches="tight"); plt.close(fig)
    # 3. error vs time
    fig, axs = plt.subplots(len(logs), 1, figsize=(13, 3.2 * len(logs)), sharex=True)
    axs = np.atleast_1d(axs)
    for ax, (name, (r, lg)) in zip(axs, logs.items()):
        S = lg[:, C.L_SEC].astype(int)
        for s in range(5):
            m = S == s
            ax.scatter(lg[m, C.L_T], lg[m, C.L_ERR], s=0.8, c=SEC_COL[s] if s != 2 else "k", label=SEC_NAME[s])
        ax.set_ylabel("error"); ax.set_title(name, fontsize=9); ax.set_ylim(-3700, 3700)
    axs[-1].set_xlabel("time since start [s]")
    axs[0].legend(fontsize=7, markerscale=8, ncol=5)
    fig.savefig(os.path.join(OUT, "error_vs_time.png"), dpi=110, bbox_inches="tight"); plt.close(fig)
    # 4. GA convergence
    h = ga["history"]
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot([d["gen"] for d in h], [d["best"] for d in h], label="best (mean + 1 sd + 80 s x fail rate)")
    ax.plot([d["gen"] for d in h], [d["median"] for d in h], label="population median", alpha=0.6)
    ax.set_ylim(min(d["best"] for d in h) - 1, min(60, max(d["median"] for d in h) + 2))
    ax.set_xlabel("generation"); ax.set_ylabel("fitness [s]"); ax.legend(); ax.grid(alpha=0.3)
    fig.savefig(os.path.join(OUT, "ga_convergence.png"), dpi=110, bbox_inches="tight"); plt.close(fig)
    print("plots written to", OUT)


if __name__ == "__main__":
    main()
