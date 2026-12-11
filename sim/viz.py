"""Interactive visualizer: sliders for the sketch's constants, Play = one simulation animated on
the track, "Run N" = Monte Carlo batch. Standard library HTTP server + one HTML page; the
simulation is the same `Sim.run` the CLI tools use (same params + seed -> same result).

    python -m sim.viz                # then open http://localhost:8765
    python -m sim.viz --port 9000
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from . import core as C
from . import model as M

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
OUT = os.path.join(HERE, "out")
PAGE = os.path.join(HERE, "viz.html")

# Slider keys: tuning triples are sent as NAME_base / NAME_pen / NAME_kp / NAME_kd
TUNINGS = ("HALF1", "HALF2", "RET_HALF1")
SCALARS = ("SPLIT_OUT_MS", "RET_SPLIT_EARLY_MS", "BAR_ARM_OUT_MS", "BAR_ARM_RET_MS", "PENALTY_ATTACK",
           "RET_HALF1_PENALTY_ATTACK", "PENALTY_RELEASE", "TURN_SPEED", "TURN_COUNTS", "BAR_PAUSE_MS")
TURNS = {"T1": 152, "T2": 500, "T3": 785, "T4": 1025, "T5": 1216, "T6": 2243, "T7": 2584, "T8": 2760,
         "T9": 2850, "T10": 2981, "T11": 3120, "T12": 3282, "T13": 3362, "T14": 3424, "T15": 3881, "T16": 4100}

# BAR_ARM out / ret recommended in RESULTS.md for the GA presets (between the last false-bar
# reading at scale 1.20 and the fastest leg at scale 1.00)
PASTE_BAR_ARM = (7600, 7600)

_lock = threading.Lock()
_sims: dict = {}
_pools: dict = {}
_cfg_mtime = [None]


def check_config():
    """Drop the cached simulators and worker pools when config.toml changes, so an edited
    config takes effect without restarting the server."""
    try:
        m = os.path.getmtime(M.CFG)
    except OSError:
        return
    with _lock:
        if _cfg_mtime[0] is None:
            _cfg_mtime[0] = m
        elif m != _cfg_mtime[0]:
            _cfg_mtime[0] = m
            _sims.clear()
            for p in _pools.values():
                p.close()
            _pools.clear()
            print("config.toml changed: reloaded", flush=True)


def flat(fw):
    d = {}
    for t in TUNINGS:
        b, p, kp, kd = fw[t]
        d.update({f"{t}_base": b, f"{t}_pen": p, f"{t}_kp": kp, f"{t}_kd": kd})
    for k in SCALARS:
        d[k] = fw[k]
    return {k: float(v) for k, v in d.items()}


def to_fw(vals):
    """Slider values on top of the sketch as it is on disk (time-based splits, as on the car)."""
    fw = M.parse_ino()
    for t in TUNINGS:
        fw[t] = tuple(float(vals[f"{t}_{x}"]) for x in ("base", "pen", "kp", "kd"))
    for k in SCALARS:
        v = vals[k]
        fw[k] = int(round(v)) if k.endswith("_MS") or k.startswith("TURN_") else float(v)
    fw.update(SWITCH_MODE=0, ARM_MODE=0)
    return fw


def model_overrides(model):
    ov = {}
    cfg = M.load_config()
    if abs(float(model.get("scale", cfg["track"]["scale"])) - cfg["track"]["scale"]) > 1e-9:
        ov["track.scale"] = float(model["scale"])
    v = float(model.get("v_oc", cfg["battery"]["v_oc_max"]))
    if abs(v - cfg["battery"]["v_oc_max"]) > 1e-9 or abs(v - cfg["battery"]["v_oc_min"]) > 1e-9:
        ov["battery.v_oc_min"] = v
        ov["battery.v_oc_max"] = v
    return ov


def get_sim(ov, var):
    key = (json.dumps(ov, sort_keys=True), var)
    with _lock:
        s = _sims.get(key)
        if s is None:
            if len(_sims) > 6:
                _sims.clear()
            s = M.Sim(var=var, overrides=ov or None)
            _sims[key] = s
    return s


def presets():
    out = []
    out.append(("Current sketch (working tree)", M.parse_ino()))
    try:
        src = subprocess.run(["git", "show", "current-best:line_follower_split/line_follower_split.ino"],
                             cwd=REPO, capture_output=True, text=True, check=True).stdout
        out.append(("current-best tag", M.parse_ino(src=src)))
    except Exception as e:   # no git / no tag
        print("current-best preset unavailable:", e)
    try:
        from .convert import time_fw
        cv = json.load(open(os.path.join(OUT, "convert.json")))
        pk = os.path.join(OUT, "pick.json")
        win = json.load(open(pk))["winner"] if os.path.exists(pk) else 0
        order = [win] + [i for i in range(len(cv["finalists"])) if i != win]
        for n, i in enumerate(order):
            f = cv["finalists"][i]
            fw = time_fw(f["genome"], f["SPLIT_OUT_MS"], f["RET_SPLIT_EARLY_MS"], *PASTE_BAR_ARM)
            out.append(("Sim winner" if n == 0 else f"Alternative #{i}", fw))
    except Exception as e:
        print("GA presets unavailable:", e)
    old = M.parse_ino()   # previous RESULTS.md winner, found on the 41 mm array model
    old.update(HALF1=(272, 0.50, 0.070, 0.37), HALF2=(300, 0.55, 0.079, 0.60), RET_HALF1=(298, 0.70, 0.077, 0.51),
               SPLIT_OUT_MS=2280, RET_SPLIT_EARLY_MS=1660, BAR_ARM_OUT_MS=8500, BAR_ARM_RET_MS=8600)
    out.append(("Old winner (41 mm model)", old))
    return [dict(name=n, values=flat(fw)) for n, fw in out]


def init_payload():
    cfg = M.load_config()
    sim = get_sim({}, 1.0)
    c = sim.center
    labels = {k: [float(c[s][0]), float(c[s][1])] for k, s in TURNS.items() if s < len(c)}
    return dict(
        presets=presets(), labels=labels,
        page=dict(W_mm=sim.info["W_mm"], H_mm=sim.info["H_mm"]),
        model=dict(scale=cfg["track"]["scale"], v_oc=cfg["battery"]["v_oc_max"]),
        car=dict(track_width_mm=cfg["chassis"]["track_width_mm"], wheel_diam_mm=cfg["chassis"]["wheel_diam_mm"],
                 ahead_mm=cfg["sensor"]["ahead_mm"], pitch_mm=cfg["sensor"]["pitch_mm"], chassis_diam_mm=165.0),
    )


def run_one(req):
    fw = to_fw(req["values"])
    model = req.get("model", {})
    var = 1.0 if model.get("variance", True) else 0.0
    ov = model_overrides(model)
    sim = get_sim(ov, var)
    scale = sim.cfg["track"]["scale"]
    seed = int(model.get("seed", 1))
    r, lg = sim.run(fw, seed, log=True)
    k = 1000.0 / scale        # world m -> page mm
    cols = dict(t=lg[:, C.L_T], x=lg[:, C.L_X] * k, y=lg[:, C.L_Y] * k, psi=lg[:, C.L_PSI], s=lg[:, C.L_S],
                err=lg[:, C.L_ERR], left=lg[:, C.L_LEFT], right=lg[:, C.L_RIGHT], v=lg[:, C.L_V],
                sec=lg[:, C.L_SEC], pen=lg[:, C.L_PEN])
    log = {n: np.round(a.astype(float), 4).tolist() for n, a in cols.items()}
    st = int(r[C.R_STATUS])
    fail = None
    if st != 0:
        fs = float(r[C.R_FAIL_S])
        i = int(np.clip(round(fs * 1000 / scale), 0, len(sim.center) - 1))
        fail = dict(s_m=fs, center_xy=[float(sim.center[i][0]), float(sim.center[i][1])],
                    car_xy=[log["x"][-1], log["y"][-1]] if log["x"] else None)
    return dict(status=st, status_name=C.STATUS_NAMES[st], total=float(r[C.R_TOTAL]),
                out_leg_ms=float(r[C.R_OUTLEG]), ret_leg_ms=float(r[C.R_RETLEG]),
                spin_deg=float(r[C.R_SPIN_DEG]), scale=scale, seed=seed, fail=fail, log=log)


def run_many(req):
    from .parallel import Pool
    fw = to_fw(req["values"])
    model = req.get("model", {})
    var = 1.0 if model.get("variance", True) else 0.0
    ov = model_overrides(model)
    n = int(np.clip(int(req.get("n", 50)), 1, 2000))
    seed0 = int(model.get("seed", 1))
    seeds = list(range(seed0, seed0 + n))
    with _lock:
        pool = _pools.get(var)
        if pool is None:
            pool = _pools[var] = Pool(var=var)
    chunks = [seeds[i:i + 10] for i in range(0, n, 10)]
    R = np.vstack(pool.map([(ov, fw, ch) for ch in chunks]))
    d = M.summarize(R)
    ok = R[:, 0] == 0
    return dict(n=n, success=float(ok.mean()),
                mean=float(R[ok, C.R_TOTAL].mean()) if ok.any() else None,
                sd=float(R[ok, C.R_TOTAL].std()) if ok.sum() > 1 else None,
                best=float(R[ok, C.R_TOTAL].min()) if ok.any() else None,
                p90=d.get("p90"), fails=d["fails"],
                out_leg_ms=float(np.median(R[ok, C.R_OUTLEG])) if ok.any() else None,
                ret_leg_ms=float(np.median(R[ok, C.R_RETLEG])) if ok.any() else None)


def track_png(scale):
    ov = {} if scale is None else {"track.scale": scale}
    cfg = M.load_config(overrides=ov or None)
    sc = cfg["track"]["scale"]
    path = os.path.join(HERE, "track", "cache", f"viz_track_{sc:.3f}.png")
    if not os.path.exists(path):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.image as mpimg
        g = get_sim(ov, 1.0).gmap
        mpimg.imsave(path, g, cmap="gray", vmin=0, vmax=255)
    return open(path, "rb").read()


class H(BaseHTTPRequestHandler):
    def log_message(self, fmt, *a):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj).encode(), "application/json")

    def do_GET(self):
        try:
            check_config()
            if self.path in ("/", "/index.html"):
                self._send(200, open(PAGE, "rb").read(), "text/html; charset=utf-8")
            elif self.path.startswith("/track.png"):
                q = self.path.partition("?scale=")[2]
                self._send(200, track_png(float(q) if q else None), "image/png")
            elif self.path == "/api/init":
                self._json(init_payload())
            else:
                self._send(404, b"not found", "text/plain")
        except Exception as e:
            self._json({"error": repr(e)}, 500)

    def do_POST(self):
        try:
            check_config()
            req = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            if self.path == "/api/run":
                self._json(run_one(req))
            elif self.path == "/api/many":
                self._json(run_many(req))
            else:
                self._send(404, b"not found", "text/plain")
        except Exception as e:
            self._json({"error": repr(e)}, 500)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    print("warming up the simulator (first run compiles/loads, ~10 s)...", flush=True)
    get_sim({}, 1.0).run(M.parse_ino(), 1)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), H)
    print(f"sim visualizer: http://localhost:{a.port}   (Ctrl+C to stop)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for p in _pools.values():
            p.close()


if __name__ == "__main__":
    main()
