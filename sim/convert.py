"""'Put the times back': turn a position-switched GA genome into firmware constants.

    python -m sim.convert            # uses sim/out/ga.json, writes sim/out/convert.json

1. Run the genome with position switching; SPLIT_OUT_MS = median time the car crosses s_out.
2. RET_SPLIT_EARLY_MS = median of (outLegMs - SPLIT_OUT_MS - time the return crosses s_ret),
   so the firmware's splitRetMs = outLegMs - SPLIT_OUT_MS - RET_SPLIT_EARLY_MS lands on s_ret.
3. BAR_ARM_OUT_MS / BAR_ARM_RET_MS: after every 6-sensor event away from the bars and before
   the earliest real bar arrival (with margin).
4. Re-simulate with the firmware's real time switching + time arming; if it is noticeably worse,
   grid-search SPLIT_OUT_MS and RET_SPLIT_EARLY_MS with the gains fixed.
"""
from __future__ import annotations

import argparse
import json
import os

import numpy as np

from . import core as C
from . import model as M
from .ga import OUT, fitness_from, genome_to_fw
from .parallel import Pool


def chunks(seeds, k=25):
    return [seeds[i:i + k] for i in range(0, len(seeds), k)]


def run_fw(pool, fw, seeds, ov=None):
    R = pool.map([(ov or {}, fw, ch) for ch in chunks(seeds)])
    return np.vstack(R)


def stats(R):
    f, p, m, sd = fitness_from(R)
    d = M.summarize(R)
    return dict(fitness=f, success=p, mean=m, sd=sd, p90=d["p90"], fails=d["fails"])


def time_fw(g, split_out, early, arm_out, arm_ret):
    fw = genome_to_fw(g)
    fw.update(SWITCH_MODE=0, SPLIT_OUT_MS=int(split_out), RET_SPLIT_EARLY_MS=int(early), AUTO_SPLIT_RET=1,
              ARM_MODE=0, BAR_ARM_OUT_MS=int(arm_out), BAR_ARM_RET_MS=int(arm_ret))
    return fw


def convert(pool, g, n=300, seed0=500000, search=True):
    g = np.asarray(g, float)
    seeds = list(range(seed0, seed0 + n))
    fw_pos = genome_to_fw(g)
    Rp = run_fw(pool, fw_pos, seeds)
    ok = (Rp[:, 0] == 0) & (Rp[:, C.R_TCROSS_OUT] > 0) & (Rp[:, C.R_TCROSS_RET] > 0)
    tco = Rp[ok, C.R_TCROSS_OUT]
    split_out = int(round(np.median(tco) / 10) * 10)
    early_runs = Rp[ok, C.R_OUTLEG] - split_out - Rp[ok, C.R_TCROSS_RET]
    early = int(round(np.median(early_runs) / 10) * 10)
    bar_out = Rp[ok, C.R_BAR_OUT_MS]; bar_ret = Rp[ok, C.R_BAR_RET_MS]
    risk_out = Rp[ok, C.R_RISK_OUT_MS]; risk_ret = Rp[ok, C.R_RISK_RET_MS]
    lr_out = float(risk_out.max()) if (risk_out > 0).any() else 0.0
    lr_ret = float(risk_ret.max()) if (risk_ret > 0).any() else 0.0
    # Arm late enough to skip every false-bar risk, early enough to catch the bar on a fast run
    # (1st percentile of arrival, minus 8 % for batteries fresher than the sim's range).
    arm_out = int(np.floor(min(np.percentile(bar_out, 1) * 0.92, np.percentile(bar_out, 1) - 600) / 100) * 100)
    arm_ret = int(np.floor(min(np.percentile(bar_ret, 1) * 0.92, np.percentile(bar_ret, 1) - 600) / 100) * 100)
    arm_note = []
    if arm_out <= lr_out:
        arm_note.append(f"outbound: false-bar risk at {lr_out:.0f} ms is after the arm window")
    if arm_ret <= lr_ret:
        arm_note.append(f"return: false-bar risk at {lr_ret:.0f} ms is after the arm window")
    pos = stats(Rp)
    fw_t = time_fw(g, split_out, early, arm_out, arm_ret)
    Rt = run_fw(pool, fw_t, seeds)
    tim = stats(Rt)
    res = dict(genome=g.tolist(), position=pos, SPLIT_OUT_MS=split_out,
               split_out_spread_ms=[float(np.percentile(tco, 10)), float(np.percentile(tco, 90))],
               RET_SPLIT_EARLY_MS=early,
               early_spread_ms=[float(np.percentile(early_runs, 10)), float(np.percentile(early_runs, 90))],
               out_leg_ms=[float(np.percentile(Rp[ok, C.R_OUTLEG], q)) for q in (5, 50, 95)],
               ret_leg_ms=[float(np.percentile(Rp[ok, C.R_RETLEG], q)) for q in (5, 50, 95)],
               bar_out_ms_p1_p50=[float(np.percentile(bar_out, 1)), float(np.median(bar_out))],
               bar_ret_ms_p1_p50=[float(np.percentile(bar_ret, 1)), float(np.median(bar_ret))],
               latest_false_bar_risk_ms=[lr_out, lr_ret], BAR_ARM_OUT_MS=arm_out, BAR_ARM_RET_MS=arm_ret,
               arm_notes=arm_note, time_based=tim)
    worse = (tim["fitness"] > pos["fitness"] + 0.3) or (tim["success"] < pos["success"] - 0.02)
    res["time_based_worse"] = bool(worse)
    if search and worse:
        grid_seeds = list(range(seed0 + 10000, seed0 + 10040))
        cands = [(so, er) for so in range(split_out - 800, split_out + 801, 100)
                 for er in range(early - 800, early + 801, 100)]
        R = pool.map([({}, time_fw(g, so, er, arm_out, arm_ret), grid_seeds) for so, er in cands])
        sc = sorted(((fitness_from(r)[0], c) for r, c in zip(R, cands)))
        best = sc[0][1]
        Rb = run_fw(pool, time_fw(g, best[0], best[1], arm_out, arm_ret), seeds)
        res["local_search"] = dict(SPLIT_OUT_MS=best[0], RET_SPLIT_EARLY_MS=best[1], grid_top=[(float(f), c) for f, c in sc[:5]],
                                   time_based=stats(Rb))
        if stats(Rb)["fitness"] < tim["fitness"]:
            res["SPLIT_OUT_MS"], res["RET_SPLIT_EARLY_MS"] = best
            res["time_based"] = stats(Rb)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=300)
    ap.add_argument("--alts", type=int, default=5, help="also convert the next finalists")
    a = ap.parse_args()
    ga = json.load(open(os.path.join(OUT, "ga.json")))
    out = {}
    with Pool() as pool:
        cur = M.parse_ino()
        Rc = run_fw(pool, cur, list(range(500000, 500000 + a.n)))
        out["current_firmware"] = stats(Rc)
        ok = Rc[:, 0] == 0
        out["current_firmware"]["out_leg_ms"] = float(np.median(Rc[ok, C.R_OUTLEG]))
        out["current_firmware"]["ret_leg_ms"] = float(np.median(Rc[ok, C.R_RETLEG]))
        print("current firmware (time-based, as in the sketch):", out["current_firmware"])
        conv = []
        for i, d in enumerate(ga["final"][:a.alts]):
            r = convert(pool, d["genome"], n=a.n if i == 0 else max(150, a.n // 2), search=True)
            conv.append(r)
            print(f"\nfinalist {i}: genome {np.round(d['genome'], 3).tolist()}")
            print(f"  position-based: {r['position']}")
            print(f"  SPLIT_OUT_MS {r['SPLIT_OUT_MS']} (10-90 % {np.round(r['split_out_spread_ms'])})  RET_SPLIT_EARLY_MS {r['RET_SPLIT_EARLY_MS']}"
                  f" (10-90 % {np.round(r['early_spread_ms'])})  BAR_ARM {r['BAR_ARM_OUT_MS']}/{r['BAR_ARM_RET_MS']} {r['arm_notes']}")
            print(f"  time-based:     {r['time_based']}  worse={r['time_based_worse']}")
            if "local_search" in r:
                print(f"  local search -> {r['local_search']['SPLIT_OUT_MS']}/{r['local_search']['RET_SPLIT_EARLY_MS']}: {r['local_search']['time_based']}")
        out["finalists"] = conv
    json.dump(out, open(os.path.join(OUT, "convert.json"), "w"), indent=1, default=float)
    print("wrote", os.path.join(OUT, "convert.json"))


if __name__ == "__main__":
    main()
