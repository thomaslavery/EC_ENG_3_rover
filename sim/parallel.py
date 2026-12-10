"""Process pool for Monte Carlo batches. Each task = (overrides dict, firmware dict, seeds).
Workers cache one Sim per distinct config override set."""
from __future__ import annotations

import json
import os
from multiprocessing import get_context

import numpy as np

_SIMS = {}
_BASE = {}


def _init(base_overrides, var):
    os.environ.setdefault("NUMBA_NUM_THREADS", "1")
    _BASE["ov"] = dict(base_overrides or {})
    _BASE["var"] = var


def _sim_for(ov):
    from . import model as M
    full = dict(_BASE["ov"]); full.update(ov or {})
    key = json.dumps(full, sort_keys=True)
    s = _SIMS.get(key)
    if s is None:
        if len(_SIMS) > 6:
            _SIMS.clear()
        s = M.Sim(var=_BASE["var"], overrides=full)
        if "_nofail" in full:
            pass
        _SIMS[key] = s
    return s


def _task(args):
    ov, fw, seeds = args
    from . import core as C
    ov = dict(ov or {})
    nofail = ov.pop("_nofail", 0)
    sim = _sim_for(ov)
    sim.P[C.P_NOFAIL] = nofail
    return sim.run_many(fw, seeds)


class Pool:
    def __init__(self, base_overrides=None, var=1.0, processes=None):
        n = processes or max(1, (os.cpu_count() or 2) - 1)
        self.pool = get_context("spawn").Pool(n, initializer=_init, initargs=(base_overrides, var))
        self.n = n

    def map(self, tasks, chunksize=1):
        """tasks: list of (overrides, fw, seeds) -> list of result arrays"""
        return self.pool.map(_task, tasks, chunksize=chunksize)

    def close(self):
        self.pool.close(); self.pool.join()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


def split_seeds(seeds, parts):
    seeds = list(seeds)
    k = max(1, len(seeds) // parts)
    return [seeds[i:i + k] for i in range(0, len(seeds), k)]
