"""Glue: config -> parameter arrays, track loading, firmware constants (parsed from the .ino
or from the tuning history), and convenience wrappers around core.simulate."""
from __future__ import annotations

import copy
import hashlib
import math
import os
import re
import tomllib

import numpy as np
from scipy.ndimage import gaussian_filter

from . import core as C

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
INO = os.path.join(REPO, "line_follower_split", "line_follower_split.ino")
CFG = os.path.join(HERE, "config.toml")
TRACK_BASE = os.path.join(HERE, "track", "track_base.npz")


# ---------------------------------------------------------------- config
def load_config(path=CFG, overrides=None):
    with open(path, "rb") as f:
        cfg = tomllib.load(f)
    if overrides:
        for k, v in overrides.items():
            sec, key = k.split(".")
            cfg[sec][key] = v
    return cfg


def build_P(cfg, var=1.0):
    t, s, tm, ch, ti, mo, ba, st, fa, mc = (cfg[k] for k in
                                           ("track", "sensor", "timing", "chassis", "tire", "motor",
                                            "battery", "start", "fail", "mc"))
    P = np.zeros(C.NP)
    P[C.P_SCALE] = t["scale"]
    P[C.P_PITCH] = s["pitch_mm"] / 1000
    P[C.P_AHEAD] = s["ahead_mm"] / 1000
    P[C.P_LATOFF] = s["lateral_offset_mm"] / 1000
    P[C.P_REFL_VAR] = t["reflect_var"]
    P[C.P_AMB] = t["ambient"]
    P[C.P_TILEW] = t["tile_w_mm"]
    P[C.P_TILEH] = t["tile_h_mm"]
    P[C.P_TILESHIFT] = t["tile_shift_mm"]
    P[C.P_SEAM_GAIN] = t["seam_gain"]
    P[C.P_NOISE_REL] = s["noise_rel"]
    P[C.P_NOISE_ABS] = s["noise_abs_us"]
    P[C.P_QUANT] = s["quant_us"]
    P[C.P_TIMEOUT_US] = s["timeout_us"]
    P[C.P_READ_US] = tm["read_us"]
    P[C.P_READ_SAMPLE_US] = tm["read_sample_us"]
    P[C.P_OVERHEAD_US] = tm["loop_overhead_us"]
    P[C.P_JITTER] = tm["jitter_rel"]
    P[C.P_CLOCK_ERR] = tm["clock_err"]
    P[C.P_DT] = tm["physics_dt"]
    P[C.P_MASS] = ch["mass"]
    P[C.P_IZ] = ch["yaw_inertia"]
    P[C.P_W] = ch["track_width_mm"] / 1000
    P[C.P_RW] = ch["wheel_diam_mm"] / 2000
    P[C.P_CG_BEHIND] = ch["cg_behind_axle_mm"] / 1000
    P[C.P_CG_H] = ch["cg_height_mm"] / 1000
    P[C.P_CASTER_L] = ch["caster_behind_axle_mm"] / 1000
    P[C.P_CASTER_MU] = ch["caster_mu"]
    P[C.P_CRR] = ch["rolling_resist"]
    P[C.P_MU] = ti["mu"]
    P[C.P_MU_SLIDE] = ti["mu_slide_ratio"]
    P[C.P_V0] = ti["slip_v0"]
    P[C.P_SLIPK] = ti["slip_k"]
    P[C.P_R] = mo["R_ohm"] + mo["driver_R_ohm"]
    P[C.P_KE] = mo["ke"]
    P[C.P_ETA] = mo["gear_eff"]
    P[C.P_COUL] = mo["coulomb_Nm"]
    P[C.P_VISC] = mo["viscous_Nms"]
    P[C.P_JROT] = mo["rotor_inertia"]
    P[C.P_CPR] = mo["encoder_cpr"]
    P[C.P_DEADBAND] = mo["pwm_deadband"]
    P[C.P_MISMATCH] = mo["mismatch_std"]
    P[C.P_WHEEL_STD] = mo["wheel_diam_std"]
    P[C.P_VMIN] = ba["v_oc_min"]
    P[C.P_VMAX] = ba["v_oc_max"]
    P[C.P_RINT] = ba["r_int_ohm"]
    P[C.P_BRAKE] = mo.get("brake_strength", 1.0)
    P[C.P_I0] = ba["board_current_a"]
    P[C.P_S0] = st["s0_mm"] / 1000
    P[C.P_S0_STD] = st["s0_std_mm"] / 1000
    P[C.P_LAT_STD] = st["lat_std_mm"] / 1000
    P[C.P_HEAD_STD] = st["heading_std_deg"]
    P[C.P_LOST_S] = fa["lost_s"]
    P[C.P_OFFLINE] = fa["off_line_mm"] / 1000
    P[C.P_BAR_TOL] = fa["bar_tol_mm"] / 1000
    P[C.P_TMAX] = fa["timeout_s"]
    P[C.P_MU_STD] = mc["mu_std"]
    P[C.P_CASTER_MU_STD] = mc["caster_mu_std"]
    P[C.P_JROT_STD] = mc["rotor_inertia_std"]
    P[C.P_VAR] = var
    return P


def sensor_model(cfg, CAL):
    """RC sensor model raw_us = a_i / (R + ambient), R = rb_i + (1 - rb_i) * gray.
    a_i, rb_i chosen so white paper -> minVal_i and printed black -> maxVal_i (or
    black_ratio * minVal_i for the sensors that saturated at 2500 during calibration)."""
    amb = cfg["track"]["ambient"]
    ratio = cfg["sensor"]["black_ratio"]
    mn = CAL[:8].astype(float); mx = CAL[8:].astype(float)
    a = mn * (1 + amb)
    tb = np.where(mx < 2500, mx, np.maximum(2500 * 1.08, ratio * mn))
    rb = a / tb - amb
    return a, rb


# ---------------------------------------------------------------- track
_track_cache = {}


CORE_DARK = 0.8   # raster darkness that counts as the black core (6.8 mm wide at scale 1.0)


def _thin_halo(g, res_mm, halo_page_mm, halo_dark):
    """Black core (darkness >= CORE_DARK) kept as is; outside it, darkness falls linearly from
    halo_dark at the core edge to 0 at halo_page_mm; everything else is white paper."""
    from scipy.ndimage import distance_transform_edt
    dark = 1.0 - g / 255.0
    core = dark >= CORE_DARK
    d = distance_transform_edt(~core, sampling=res_mm).astype(np.float32)
    if halo_page_mm > 0:
        edge = halo_dark * np.clip(1.0 - d / halo_page_mm, 0.0, 1.0)
    else:
        edge = np.zeros_like(d)
    newdark = np.where(core, dark, edge * (d > 0))
    return (255.0 * (1.0 - newdark)).astype(np.float32)


def load_track(cfg):
    """Returns (gmap uint8 blurred by the sensor footprint, res_mm, center_mm, info dict)."""
    sigma_mm = cfg["sensor"]["footprint_sigma_mm"] / cfg["track"]["scale"]   # in page mm
    gamma = float(cfg["track"].get("print_gamma", 1.0))
    halo_mm = float(cfg["track"].get("halo_mm", -1.0))          # < 0: keep the PDF raster's halo
    halo_dark = float(cfg["track"].get("halo_dark", 0.5))
    halo_page = halo_mm / cfg["track"]["scale"] if halo_mm >= 0 else -1.0
    key = (round(sigma_mm, 4), round(gamma, 3), round(halo_page, 3), round(halo_dark, 3))
    if key in _track_cache:
        return _track_cache[key]
    z = np.load(TRACK_BASE)
    tag = f"_h{key[2]:.3f}_d{key[3]:.3f}" if halo_mm >= 0 else ""
    cache = os.path.join(HERE, "track", "cache", f"gmap_s{key[0]:.4f}_g{key[1]:.3f}{tag}.npy")
    os.makedirs(os.path.dirname(cache), exist_ok=True)
    res_store = 0.5
    if os.path.exists(cache):
        gmap = np.load(cache)
    else:
        g = z["gray"].astype(np.float32)
        if halo_mm >= 0:   # replace the PDF's wide grey gradient by a thin printed edge
            g = _thin_halo(g, float(z["res_mm"]), halo_page, halo_dark)
        if gamma != 1.0:   # dot gain: printed greys come out darker than the file's grey
            g = 255.0 * (g / 255.0) ** gamma
        res0 = float(z["res_mm"])
        g = gaussian_filter(g, sigma_mm / res0, mode="constant", cval=255.0)
        f = int(round(res_store / res0))
        H, W = g.shape[0] // f * f, g.shape[1] // f * f
        g = g[:H, :W].reshape(H // f, f, W // f, f).mean(axis=(1, 3))
        gmap = np.clip(np.round(g), 0, 255).astype(np.uint8)
        np.save(cache, gmap)
    info = dict(H_mm=float(z["H_mm"]), W_mm=float(z["W_mm"]), start_bar=z["start_bar"],
                turn_bar=z["turn_bar"], gray=None)
    out = (gmap, res_store, np.ascontiguousarray(z["center"]), info)
    _track_cache[key] = out
    return out


# ---------------------------------------------------------------- firmware constants
FW_DEFAULT = dict(
    HALF1=(220, 2.1, 0.034, 0.15), HALF2=(275, 1.8, 0.04, 0.35), RET_HALF1=(235, 2.1, 0.05, 0.15),
    SPLIT_OUT_MS=5000, SPLIT_RET_MS=8000, AUTO_SPLIT_RET=1, RET_SPLIT_EARLY_MS=100,
    PENALTY_ATTACK=1.0, RET_HALF1_PENALTY_ATTACK=1.0, PENALTY_RELEASE=0.03, MIN_BASE_SPEED=40,
    D_ALPHA=0.5, ERROR_SIGN=1, LOOP_PERIOD_US=5000, START_DELAY_MS=2000,
    CROSSBAR_SENSORS=6, BAR_THRESHOLD=450, BAR_WINDOW_MS=12, CROSSBAR_SAMPLES=1,
    BAR_ARM_OUT_MS=10000, BAR_ARM_RET_MS=12000, END_LOST_MS=0, LOST_THRESHOLD=200,
    BLACK_THRESHOLD=700, TURN_SPEED=255, TURN_COUNTS=280, BAR_PAUSE_MS=50, TURN_PAUSE_MS=0,
    TURN_TIMEOUT_MS=4000,
    minVal=(978, 680, 794, 657, 702, 711, 862, 885), maxVal=(2500, 2500, 2488, 2139, 2046, 2500, 2500, 2500),
    # simulator-only: 0 = firmware time switching, 1 = position switching at s_out / s_ret (mm)
    SWITCH_MODE=0, S_OUT_MM=1800.0, S_RET_MM=1800.0,
    # simulator-only: 0 = BAR_ARM times, 1 = bar detector armed in the last ARM_POS_MM of each leg
    ARM_MODE=0, ARM_POS_MM=300.0,
)


def _num(expr):
    expr = expr.strip().rstrip("fFuUlL")
    if not re.fullmatch(r"[-+*/(). 0-9eE]+", expr):
        raise ValueError(expr)
    return eval(expr, {"__builtins__": {}})


def parse_ino(path=INO, src=None):
    """Read the sketch's constants as they are in the working tree (or from `src` text)."""
    if src is None:
        src = open(path, encoding="utf-8").read()
    src = re.sub(r"//[^\n]*", "", src)
    fw = copy.deepcopy(FW_DEFAULT)
    for m in re.finditer(r"const\s+Tuning\s+(\w+)\s*=\s*\{([^}]*)\}", src):
        fw[m.group(1)] = tuple(_num(x) for x in m.group(2).split(","))
    for m in re.finditer(r"const\s+(?:unsigned\s+long|long|int|float|uint16_t)\s+(\w+)\s*=\s*([^;{]+);", src):
        try:
            fw[m.group(1)] = _num(m.group(2))
        except ValueError:
            pass
    for m in re.finditer(r"const\s+uint16_t\s+(\w+)\[8\]\s*=\s*\{([^}]*)\}", src):
        fw[m.group(1)] = tuple(int(x) for x in m.group(2).split(","))
    for m in re.finditer(r"#define\s+(AUTO_SPLIT_RET)\s+(\d+)", src):
        fw[m.group(1)] = int(m.group(2))
    return fw


def build_F(fw):
    F = np.zeros(C.NF)
    F[C.F_H1:C.F_H1 + 4] = fw["HALF1"]
    F[C.F_H2:C.F_H2 + 4] = fw["HALF2"]
    F[C.F_RH1:C.F_RH1 + 4] = fw["RET_HALF1"]
    F[C.F_ATTACK] = fw["PENALTY_ATTACK"]
    F[C.F_RET_ATTACK] = fw["RET_HALF1_PENALTY_ATTACK"]
    F[C.F_RELEASE] = fw["PENALTY_RELEASE"]
    F[C.F_MINBASE] = fw["MIN_BASE_SPEED"]
    F[C.F_DALPHA] = fw["D_ALPHA"]
    F[C.F_ERRSIGN] = fw["ERROR_SIGN"]
    F[C.F_LOOP_US] = fw["LOOP_PERIOD_US"]
    F[C.F_START_DELAY] = fw["START_DELAY_MS"]
    F[C.F_CB_SENSORS] = fw["CROSSBAR_SENSORS"]
    F[C.F_BAR_THR] = fw["BAR_THRESHOLD"]
    F[C.F_BAR_WIN] = fw["BAR_WINDOW_MS"]
    F[C.F_CB_SAMPLES] = fw["CROSSBAR_SAMPLES"]
    F[C.F_ARM_OUT] = fw["BAR_ARM_OUT_MS"]
    F[C.F_ARM_RET] = fw["BAR_ARM_RET_MS"]
    F[C.F_END_LOST] = fw["END_LOST_MS"]
    F[C.F_LOST_THR] = fw["LOST_THRESHOLD"]
    F[C.F_BLACK_THR] = fw["BLACK_THRESHOLD"]
    F[C.F_TURN_SPEED] = fw["TURN_SPEED"]
    F[C.F_TURN_COUNTS] = fw["TURN_COUNTS"]
    F[C.F_BAR_PAUSE] = fw["BAR_PAUSE_MS"]
    F[C.F_TURN_PAUSE] = fw["TURN_PAUSE_MS"]
    F[C.F_TURN_TIMEOUT] = fw["TURN_TIMEOUT_MS"]
    F[C.F_SPLIT_OUT] = fw["SPLIT_OUT_MS"]
    F[C.F_SPLIT_RET] = fw["SPLIT_RET_MS"]
    F[C.F_AUTO] = fw["AUTO_SPLIT_RET"]
    F[C.F_EARLY] = fw["RET_SPLIT_EARLY_MS"]
    F[C.F_SWITCH_MODE] = fw["SWITCH_MODE"]
    F[C.F_S_OUT] = fw["S_OUT_MM"] / 1000.0
    F[C.F_S_RET] = fw["S_RET_MM"] / 1000.0
    F[C.F_ARM_MODE] = fw.get("ARM_MODE", 0)
    F[C.F_ARM_POS] = fw.get("ARM_POS_MM", 300.0) / 1000.0
    return F


def cal_array(fw):
    return np.array(list(fw["minVal"]) + list(fw["maxVal"]), dtype=np.int64)


# ---------------------------------------------------------------- tuning history (prompt sec. 7)
def history():
    """Rows 1..11 of the tuning history as firmware dicts (missing entries inherit the
    previous row). Spin: rows 1-3 were a line-seeking spin at PWM 120-150 (approximated as
    a fixed PWM-135 spin of 400 counts), row 4 PWM 170 / 430 counts, rows 5-6 PWM 255 /
    290, rows 7+ PWM 255 / 280. CROSSBAR_SAMPLES 2 -> 1 at row 7."""
    rows = [
        ("1 ab15047", (135, 1.8, 0.04, 0.15), (220, 1.6, 0.04, 0.3), None, 5800, 500, 0.7),
        ("2 df3ac14", (170, 1.8, 0.032, 0.15), (220, 1.6, 0.04, 0.3), (150, 1.8, 0.05, 0.15), 5800, 200, 0.7),
        ("3 wc", (170, 1.8, 0.032, 0.15), (220, 1.6, 0.04, 0.3), (160, 1.8, 0.055, 0.15), 5600, 100, None),
        ("4 wc", (170, 1.8, 0.032, 0.15), (220, 1.6, 0.04, 0.35), (160, 1.8, 0.055, 0.15), None, None, None),
        ("5 wc", None, (255, 2.3, 0.04, 0.35), None, None, None, None),
        ("6 wc", None, (265, 2.5, 0.04, 0.35), (235, 2.5, 0.055, 0.15), None, -100, None),
        ("7 c56e35a", (220, 2.3, 0.032, 0.15), (235, 2.5, 0.04, 0.35), (235, 2.5, 0.05, 0.15), 5000, -200, 0.9),
        ("8 stash (reverted)", (210, 1.5, 0.032, 0.15), (235, 1.8, 0.035, 0.27), (235, 2.3, 0.05, 0.15), 5000, -200, 1.0),
        ("9 ce6cf92 current-best", (220, 2.3, 0.032, 0.15), (235, 2.1, 0.04, 0.35), (235, 2.5, 0.05, 0.15), 5000, 0, 0.9),
        ("10 wc", (220, 2.1, 0.034, 0.15), (245, 2.1, 0.04, 0.35), (235, 2.5, 0.05, 0.15), 5000, None, 0.9),
        ("11 working tree", (220, 2.1, 0.034, 0.15), (275, 1.8, 0.04, 0.35), (235, 2.1, 0.05, 0.15), 5000, 100, 1.0),
    ]
    out = []
    prev = copy.deepcopy(FW_DEFAULT)
    prev_by_row = {}
    for i, (name, h1, h2, rh1, so, early, att) in enumerate(rows, start=1):
        fw = copy.deepcopy(prev if i != 9 else prev_by_row[7])   # row 9 branches from row 7, not the stash
        if h1: fw["HALF1"] = h1
        if h2: fw["HALF2"] = h2
        if i == 1:
            fw["RET_HALF1"] = h1            # no RET_HALF1 yet: used HALF1
        elif rh1:
            fw["RET_HALF1"] = rh1
        if so: fw["SPLIT_OUT_MS"] = so
        if early is not None: fw["RET_SPLIT_EARLY_MS"] = early
        if att is not None: fw["PENALTY_ATTACK"] = att
        if i <= 3:
            fw.update(TURN_SPEED=135, TURN_COUNTS=400, BAR_PAUSE_MS=0)
        elif i == 4:
            fw.update(TURN_SPEED=170, TURN_COUNTS=430, BAR_PAUSE_MS=50)
        elif i <= 6:
            fw.update(TURN_SPEED=255, TURN_COUNTS=290, BAR_PAUSE_MS=50)
        else:
            fw.update(TURN_SPEED=255, TURN_COUNTS=280, BAR_PAUSE_MS=50)
        fw["CROSSBAR_SAMPLES"] = 2 if i <= 6 else 1
        fw["name"] = name
        out.append(fw)
        prev_by_row[i] = fw
        prev = fw
    return out


# ---------------------------------------------------------------- run wrappers
class Sim:
    """Holds the arrays for one config; .run(fw, seed) -> result vector."""

    def __init__(self, cfg=None, var=1.0, overrides=None):
        self.cfg = cfg if cfg is not None else load_config(overrides=overrides)
        self.P = build_P(self.cfg, var)
        self.gmap, res, self.center, self.info = load_track(self.cfg)
        self.P[C.P_GMAP_RES] = res
        self.P[C.P_PAGE_H] = self.info["H_mm"]
        self.L = (len(self.center) - 1) * 1.0 * self.cfg["track"]["scale"] / 1000.0
        self._log = np.zeros((1, C.NL))

    def arrays(self, fw):
        CAL = cal_array(fw)
        SA, SB = sensor_model(self.cfg, CAL)
        return build_F(fw), SA, SB, CAL

    def run(self, fw, seed, log=False, nlog=12000):
        F, SA, SB, CAL = self.arrays(fw)
        lg = np.zeros((nlog, C.NL)) if log else self._log
        r = C.simulate(self.P, F, SA, SB, CAL, self.gmap, self.center, seed, lg, log)
        if log:
            return r, lg[: int(r[C.NR - 1])]
        return r

    def run_many(self, fw, seeds):
        F, SA, SB, CAL = self.arrays(fw)
        return np.array([C.simulate(self.P, F, SA, SB, CAL, self.gmap, self.center, int(s), self._log, False)
                         for s in seeds])


def summarize(R):
    ok = R[:, C.R_STATUS] == 0
    tt = R[ok, C.R_TOTAL]
    d = dict(n=len(R), success=ok.mean(),
             mean=float(tt.mean()) if ok.any() else math.nan,
             std=float(tt.std()) if ok.sum() > 1 else 0.0,
             p90=float(np.percentile(tt, 90)) if ok.any() else math.nan)
    fails = {}
    for st in R[~ok, C.R_STATUS].astype(int):
        fails[C.STATUS_NAMES[st]] = fails.get(C.STATUS_NAMES[st], 0) + 1
    d["fails"] = fails
    return d
