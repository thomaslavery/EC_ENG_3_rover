"""Genetic algorithm over the per-section tunings, with POSITION-based section switching.

    python -m sim.ga                    # defaults: pop 96, 100 generations, 20 runs / individual
    python -m sim.ga --gens 40 --pop 64 # quicker

Fixed: PENALTY_ATTACK = RET_HALF1_PENALTY_ATTACK = 1, PENALTY_RELEASE = 0.03, the fixed
255 PWM / 280 count spin, bar detection constants. During the GA the bar detector is armed
by position (last ARM_POS_MM of each leg) so the old BAR_ARM times don't penalize faster
cars; convert.py turns that back into BAR_ARM times.

Genome: per section (HALF1, HALF2, RET_HALF1): baseSpeed 100-300, penaltyCoef 0.5-3.5,
kp 0.015-0.08, kd 0-0.6; plus s_out, s_ret (mm along the PDF track, i.e. at scale 1.0) in 900-3400.

Fitness (lower is better): mean + 1 std of the round-trip time over the successful runs,
plus 80 s x failure rate. Every individual's runs are pooled across generations (elites get
re-evaluated on fresh seeds each generation, so a lucky draw doesn't stick).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time

import numpy as np

from . import core as C
from . import model as M
from .parallel import Pool

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")

GENES = [  # name, lo, hi, step
    # v5 box: widened after v4 (base 100-300, coef 0.5-3.5, kp 0.015-0.08, kd 0-0.6) pinned at the edges
    ("H1_base", 100, 500, 1), ("H1_coef", 0.05, 3.5, 0.05), ("H1_kp", 0.015, 0.2, 0.001), ("H1_kd", 0.0, 1.5, 0.01),
    ("H2_base", 100, 500, 1), ("H2_coef", 0.05, 3.5, 0.05), ("H2_kp", 0.015, 0.2, 0.001), ("H2_kd", 0.0, 1.5, 0.01),
    ("RH1_base", 100, 500, 1), ("RH1_coef", 0.05, 3.5, 0.05), ("RH1_kp", 0.015, 0.2, 0.001), ("RH1_kd", 0.0, 1.5, 0.01),
    ("s_out", 900, 3400, 10), ("s_ret", 900, 3400, 10),
]
LO = np.array([g[1] for g in GENES], float)
HI = np.array([g[2] for g in GENES], float)
STEP = np.array([g[3] for g in GENES], float)
FAIL_PENALTY = 80.0


def quantize(x):
    x = np.clip(x, LO, HI)
    return np.round(x / STEP) * STEP


def genome_to_fw(g, base_fw=None):
    fw = dict(base_fw or M.parse_ino())
    fw["HALF1"] = tuple(float(v) for v in g[0:4])
    fw["HALF2"] = tuple(float(v) for v in g[4:8])
    fw["RET_HALF1"] = tuple(float(v) for v in g[8:12])
    fw.update(PENALTY_ATTACK=1.0, RET_HALF1_PENALTY_ATTACK=1.0, PENALTY_RELEASE=0.03,
              SWITCH_MODE=1, S_OUT_MM=float(g[12]), S_RET_MM=float(g[13]),
              ARM_MODE=1, ARM_POS_MM=300.0, TURN_SPEED=255, TURN_COUNTS=280, BAR_PAUSE_MS=50)
    return fw


def fw_to_genome(fw, s_out=1700.0, s_ret=1700.0):
    return quantize(np.array(list(fw["HALF1"]) + list(fw["HALF2"]) + list(fw["RET_HALF1"]) + [s_out, s_ret], float))


def fitness_from(R):
    ok = R[:, C.R_STATUS] == 0
    p = ok.mean()
    if ok.sum() == 0:
        return 200.0 + 100.0 * (1 - R[:, C.R_FAIL_S].mean() / 4.4), p, math.nan, math.nan
    t = R[ok, C.R_TOTAL]
    sd = t.std(ddof=1) if ok.sum() > 2 else 1.0
    return float(t.mean() + sd + FAIL_PENALTY * (1 - p)), float(p), float(t.mean()), float(sd)


def key_of(g):
    return tuple(np.round(g / STEP).astype(int).tolist())


def sbx(p1, p2, rng, eta=10.0):
    u = rng.random(len(p1))
    beta = np.where(u <= 0.5, (2 * u) ** (1 / (eta + 1)), (1 / (2 * (1 - u))) ** (1 / (eta + 1)))
    c1 = 0.5 * ((1 + beta) * p1 + (1 - beta) * p2)
    c2 = 0.5 * ((1 - beta) * p1 + (1 + beta) * p2)
    swap = rng.random(len(p1)) < 0.5            # uniform gene exchange on top of SBX
    c1[swap], c2[swap] = c2[swap].copy(), c1[swap].copy()
    return c1, c2


def history_seeds(sim_pool):
    """Seed genomes from the tuning history. The firmware switched sections by time; map each
    row's switch to a position by running it once in time mode and reading where it switched."""
    H = M.history()
    tasks = [({}, fw, list(range(10))) for fw in H]
    R = sim_pool.map(tasks)
    seeds = []
    sc = M.load_config()["track"]["scale"]   # genes are positions on the PDF track (scale 1.0)
    for fw, r in zip(H, R):
        ok = r[:, C.R_SWITCH_OUT_S] > 0
        s_out = float(np.median(r[ok, C.R_SWITCH_OUT_S]) * 1000 / sc) if ok.any() else 1700.0
        ok2 = r[:, C.R_SWITCH_RET_S] > 0
        s_ret = float(np.median(r[ok2, C.R_SWITCH_RET_S]) * 1000 / sc) if ok2.any() else s_out
        seeds.append((fw["name"], fw_to_genome(fw, s_out, s_ret)))
    return seeds


def run(pop_n=96, gens=100, n_runs=20, n_final=200, top_final=10, seed=12345, stall=30, overrides=None, scales=None):
    scales = list(scales or [None])

    def split(fw, seeds):
        """Spread one genome's seeds over the track scales (round robin) -> tasks."""
        out = []
        for j, sc in enumerate(scales):
            sd = seeds[j::len(scales)]
            if sd:
                out.append(({} if sc is None else {"track.scale": sc}, fw, sd))
        return out

    os.makedirs(OUT, exist_ok=True)
    rng = np.random.default_rng(seed)
    base_fw = M.parse_ino()
    db = {}            # key -> dict(g, R list)
    hist = []
    t0 = time.time()
    with Pool(base_overrides=overrides) as pool:
        seeds = history_seeds(pool)
        print("seed genomes (position switch from the time-based runs):")
        for name, g in seeds:
            print(f"  {name:24s} s_out {g[12]:.0f} s_ret {g[13]:.0f}")
        pop = [g for _, g in seeds]
        # jittered copies of the newest rows, then random fill
        newest = [g for _, g in seeds[-4:]]
        while len(pop) < pop_n // 2:
            g = newest[rng.integers(len(newest))].copy()
            pop.append(quantize(g + rng.normal(0, 0.06, len(g)) * (HI - LO)))
        while len(pop) < pop_n:
            pop.append(quantize(LO + rng.random(len(LO)) * (HI - LO)))
        best_f = math.inf; best_gen = 0
        for gen in range(gens):
            gen_seeds = list(range(100000 + gen * 1000, 100000 + gen * 1000 + n_runs))   # common random numbers
            keys = [key_of(g) for g in pop]
            todo = {}
            for k, g in zip(keys, pop):
                if k not in todo:
                    todo[k] = g
            tasks = []
            for g in todo.values():
                tasks += split(genome_to_fw(g, base_fw), gen_seeds)
            R = pool.map(tasks)
            ns = len(tasks) // max(1, len(todo))
            for i, (k, g) in enumerate(todo.items()):
                e = db.setdefault(k, dict(g=g, R=[]))
                e["R"].append(np.vstack(R[i * ns:(i + 1) * ns]))
            fits = []
            for k in keys:
                RR = np.vstack(db[k]["R"])
                fits.append(fitness_from(RR))
            F = np.array([f[0] for f in fits])
            order = np.argsort(F)
            b = order[0]
            nb = sum(len(r) for r in db[keys[b]]["R"])
            hist.append(dict(gen=gen, best=float(F[b]), median=float(np.median(F)), best_succ=fits[b][1],
                             best_mean=fits[b][2], best_sd=fits[b][3], best_runs=nb,
                             best_genome=pop[b].tolist(), elapsed=time.time() - t0))
            print(f"gen {gen:3d}  best {F[b]:.3f} (succ {fits[b][1]:.2f}, mean {fits[b][2]:.2f}, sd {fits[b][3]:.2f}, "
                  f"{nb} runs)  median {np.median(F):.2f}  [{time.time() - t0:.0f}s]", flush=True)
            if F[b] < best_f - 0.02:
                best_f = F[b]; best_gen = gen
            if gen - best_gen >= stall:
                print("stalled"); break
            # next generation
            n_elite = 4
            new = [pop[i] for i in order[:n_elite]]
            frac = gen / max(1, gens - 1)
            sig = (0.10 * (1 - frac) + 0.02 * frac) * (HI - LO)
            pm = 2.0 / len(LO)

            def tour():
                c = rng.choice(len(pop), 3, replace=False)
                return pop[c[np.argmin(F[c])]]
            while len(new) < pop_n:
                p1, p2 = tour(), tour()
                if rng.random() < 0.9:
                    c1, c2 = sbx(p1, p2, rng)
                else:
                    c1, c2 = p1.copy(), p2.copy()
                for c in (c1, c2):
                    m = rng.random(len(c)) < pm
                    c[m] += rng.normal(0, 1, m.sum()) * sig[m]
                    new.append(quantize(c))
            pop = new[:pop_n]

        # ---- finalists: top by pooled fitness among genomes with >= 2 evaluations, fresh seeds
        scored = []
        for k, e in db.items():
            RR = np.vstack(e["R"])
            if len(RR) >= 2 * n_runs:
                scored.append((fitness_from(RR)[0], k))
        scored.sort()
        finals = [db[k]["g"] for _, k in scored[:top_final]]
        fresh = list(range(900000, 900000 + n_final))
        chunks = [fresh[i:i + 25] for i in range(0, n_final, 25)]
        tasks = [t for g in finals for ch in chunks for t in split(genome_to_fw(g, base_fw), ch)]
        # current firmware in the same position-arming setup, as a reference
        cur = M.parse_ino(); cur_pos = dict(cur); cur_pos.update(ARM_MODE=1, ARM_POS_MM=300.0)
        tasks += [t for ch in chunks for t in split(cur_pos, ch)]
        R = pool.map(tasks)
    nc = len(chunks) * len(scales)
    final = []
    for i, g in enumerate(finals):
        RR = np.vstack(R[i * nc:(i + 1) * nc])
        f, p, m, sd = fitness_from(RR)
        d = M.summarize(RR)
        final.append(dict(genome=g.tolist(), fitness=f, success=p, mean=m, sd=sd, p90=d["p90"], fails=d["fails"]))
    RR = np.vstack(R[len(finals) * nc:])
    f, p, m, sd = fitness_from(RR)
    ref = dict(fitness=f, success=p, mean=m, sd=sd, fails=M.summarize(RR)["fails"])
    final.sort(key=lambda d: d["fitness"])
    res = dict(genes=[g[0] for g in GENES], history=hist, final=final, current_fw_position_armed=ref,
               settings=dict(pop=pop_n, gens=gens, n_runs=n_runs, n_final=n_final, seed=seed, scales=scales))
    json.dump(res, open(os.path.join(OUT, "ga.json"), "w"), indent=1, default=float)
    print("\nfinalists on", n_final, "fresh runs:")
    for d in final:
        print(f"  fit {d['fitness']:.2f} succ {d['success']:.3f} mean {d['mean']:.2f} sd {d['sd']:.2f}  {np.round(d['genome'], 3).tolist()}")
    print(f"  current firmware (position-armed): fit {ref['fitness']:.2f} succ {ref['success']:.3f} mean {ref['mean']:.2f}")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pop", type=int, default=96)
    ap.add_argument("--gens", type=int, default=100)
    ap.add_argument("--runs", type=int, default=20)
    ap.add_argument("--final", type=int, default=200)
    ap.add_argument("--seed", type=int, default=12345)
    ap.add_argument("--scales", type=float, nargs="*", default=None,
                    help="spread each genome's runs over these track scales (scale-robust GA)")
    a = ap.parse_args()
    run(a.pop, a.gens, a.runs, a.final, seed=a.seed, scales=a.scales)


if __name__ == "__main__":
    main()
