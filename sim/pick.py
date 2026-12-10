"""Scale-robust final pick. The track scale is fitted (1.10), not measured, so each converted
finalist is re-checked at scales 1.00 / 1.10 / 1.20:

  a) its time constants as converted at 1.10, run at each scale (what the car will do if the
     real track is a little smaller or larger than fitted);
  b) its constants re-derived at each scale (how much SPLIT_OUT_MS / RET_SPLIT_EARLY_MS /
     BAR_ARM depend on scale) and its position-switched result (the gains alone).

Winner = among finalists with >= 95 % success at every scale in (a), the lowest worst-case
fitness; if none qualifies, the lowest worst-case fitness overall.

    python -m sim.pick               # uses sim/out/convert.json, writes sim/out/pick.json
"""
from __future__ import annotations

import argparse
import json
import os

import numpy as np

from . import model as M
from .convert import convert, run_fw, stats, time_fw
from .ga import OUT
from .parallel import Pool

SCALES = [1.00, 1.10, 1.20]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=150)
    a = ap.parse_args()
    cv = json.load(open(os.path.join(OUT, "convert.json")))
    fins = cv["finalists"]
    seeds = list(range(800000, 800000 + a.n))
    cur = M.parse_ino()
    table = {i: {} for i in range(len(fins))}
    table["current"] = {}
    for sc in SCALES:
        with Pool(base_overrides={"track.scale": sc}) as pool:
            s = stats(run_fw(pool, cur, seeds)); table["current"][sc] = dict(fixed=s)
            print(f"scale {sc:.2f} current sketch: succ {s['success']:.2f} mean {s['mean']:.2f} {s['fails']}", flush=True)
            for i, f in enumerate(fins):
                fw = time_fw(f["genome"], f["SPLIT_OUT_MS"], f["RET_SPLIT_EARLY_MS"], f["BAR_ARM_OUT_MS"], f["BAR_ARM_RET_MS"])
                fixed = stats(run_fw(pool, fw, seeds))
                re = convert(pool, f["genome"], n=a.n, seed0=810000, search=False)
                table[i][sc] = dict(fixed=fixed, position=re["position"], rederived=re["time_based"],
                                    SPLIT_OUT_MS=re["SPLIT_OUT_MS"], RET_SPLIT_EARLY_MS=re["RET_SPLIT_EARLY_MS"],
                                    BAR_ARM_OUT_MS=re["BAR_ARM_OUT_MS"], BAR_ARM_RET_MS=re["BAR_ARM_RET_MS"],
                                    out_leg_ms=re["out_leg_ms"], ret_leg_ms=re["ret_leg_ms"])
                print(f"scale {sc:.2f} finalist {i}: fixed-1.10 consts succ {fixed['success']:.2f} mean {fixed['mean']:.2f} "
                      f"fit {fixed['fitness']:.2f} {fixed['fails']} | position succ {re['position']['success']:.2f} "
                      f"mean {re['position']['mean']:.2f} | re-derived SPLIT {re['SPLIT_OUT_MS']} EARLY {re['RET_SPLIT_EARLY_MS']} "
                      f"ARM {re['BAR_ARM_OUT_MS']}/{re['BAR_ARM_RET_MS']}", flush=True)
    summary = []
    for i in range(len(fins)):
        fx = [table[i][sc]["fixed"] for sc in SCALES]
        summary.append(dict(idx=i, min_success=min(d["success"] for d in fx),
                            worst_fitness=max(d["fitness"] for d in fx),
                            mean_time=[d["mean"] for d in fx],
                            rank_by_scale={sc: None for sc in SCALES}))
    for sc in SCALES:
        order = sorted(range(len(fins)), key=lambda i: table[i][sc]["fixed"]["fitness"])
        for r, i in enumerate(order):
            summary[i]["rank_by_scale"][sc] = r + 1
    ok = [d for d in summary if d["min_success"] >= 0.95]
    win = min(ok or summary, key=lambda d: d["worst_fitness"])
    print("\nfinalist | min succ | worst fit | mean time 1.0/1.1/1.2 | rank 1.0/1.1/1.2")
    for d in summary:
        print(f"   {d['idx']}     | {d['min_success']:.2f}     | {d['worst_fitness']:6.2f}   | "
              f"{' / '.join('%.2f' % t for t in d['mean_time'])} | "
              f"{' / '.join(str(d['rank_by_scale'][sc]) for sc in SCALES)}")
    print("winner: finalist", win["idx"], "(qualified)" if ok else "(none >= 95 % at every scale)")
    out = dict(scales=SCALES, winner=win["idx"], qualified=bool(ok), summary=summary,
               table={str(k): {str(sc): v for sc, v in d.items()} for k, d in table.items()})
    json.dump(out, open(os.path.join(OUT, "pick.json"), "w"), indent=1, default=float)
    print("wrote", os.path.join(OUT, "pick.json"))


if __name__ == "__main__":
    main()
