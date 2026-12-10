"""Numba simulator core: planar chassis dynamics + DC motors + battery + IR array, running a
line-for-line port of line_follower_split.ino (readLine, bar detection, onHalf2, PD with
filtered D, penalty attack/release, MIN_BASE_SPEED clamp, startTurn/turningStep/finishTurn,
AUTO_SPLIT_RET with unsigned-long wrap of RET_SPLIT_EARLY_MS, START_DELAY, BAR_ARM, ...).

Everything a run needs is packed into flat float arrays (see `model.py` for the builders):
  P   physical + variance parameters   (indices P_*)
  F   firmware constants / tuning       (indices F_*)
  SA  per-sensor RC model gain a_i      (raw_us = a_i / (R + ambient))
  SB  per-sensor black reflectance rb_i
  CAL minVal[8], maxVal[8]               (the sketch's fixed calibration)
Track: gmap (uint8, footprint-blurred gray, 255 = white, page mm grid), center (N x 2 page mm, y up).

World frame: x right, y up (page orientation), metres. Body frame: x forward, y left.
"""
import math
import numpy as np
from numba import njit

# ---------------- P indices ----------------
P_SCALE, P_PITCH, P_AHEAD, P_LATOFF, P_REFL_VAR, P_AMB, P_TILEW, P_TILEH, P_TILESHIFT, \
    P_NOISE_REL, P_NOISE_ABS, P_QUANT, P_TIMEOUT_US, P_READ_US, P_READ_SAMPLE_US, P_OVERHEAD_US, \
    P_JITTER, P_CLOCK_ERR, P_DT, P_MASS, P_IZ, P_W, P_RW, P_CG_BEHIND, P_CG_H, P_CASTER_L, \
    P_CASTER_MU, P_CRR, P_MU, P_MU_SLIDE, P_V0, P_SLIPK, P_R, P_KE, P_ETA, P_COUL, P_VISC, P_JROT, \
    P_CPR, P_DEADBAND, P_MISMATCH, P_WHEEL_STD, P_VMIN, P_VMAX, P_RINT, P_I0, P_S0, P_S0_STD, \
    P_LAT_STD, P_HEAD_STD, P_LOST_S, P_OFFLINE, P_BAR_TOL, P_TMAX, P_MU_STD, P_CASTER_MU_STD, \
    P_JROT_STD, P_VAR, P_SEAM_GAIN, P_GMAP_RES, P_PAGE_H, P_NOFAIL, P_BRAKE = range(63)
NP = 63

# ---------------- F indices ----------------
F_H1 = 0      # HALF1 base, coef, kp, kd   (0..3)
F_H2 = 4      # HALF2                      (4..7)
F_RH1 = 8     # RET_HALF1                  (8..11)
F_ATTACK, F_RET_ATTACK, F_RELEASE, F_MINBASE, F_DALPHA, F_ERRSIGN, F_LOOP_US, F_START_DELAY, \
    F_CB_SENSORS, F_BAR_THR, F_BAR_WIN, F_CB_SAMPLES, F_ARM_OUT, F_ARM_RET, F_END_LOST, F_LOST_THR, \
    F_BLACK_THR, F_TURN_SPEED, F_TURN_COUNTS, F_BAR_PAUSE, F_TURN_PAUSE, F_TURN_TIMEOUT, F_SPLIT_OUT, \
    F_SPLIT_RET, F_AUTO, F_EARLY, F_SWITCH_MODE, F_S_OUT, F_S_RET, F_ARM_MODE, F_ARM_POS = range(12, 43)
NF = 43

# ---------------- result indices ----------------
R_STATUS, R_TOTAL, R_OUTLEG, R_RETLEG, R_TCROSS_OUT, R_TCROSS_RET, R_SPLITRET, R_SPIN_DEG, \
    R_PEAK_OUT, R_PEAK_RET, R_FAIL_S, R_S_SPIN, R_S_STOP, R_CUT_COUNTS, R_RISK_OUT_MS, R_RISK_RET_MS, \
    R_BAR_OUT_MS, R_BAR_RET_MS, R_MAXLAT, R_LOST_MAX, R_SWITCH_OUT_S, R_SWITCH_RET_S, R_VBAT, \
    R_SPIN_DEG_CUT, R_RISK_OUT_S, R_RISK_RET_S, R_RISK_OUT_N, R_RISK_RET_N, R_ARRIVE_V = range(29)
NR = 32

STATUS_NAMES = ["ok", "lost line", "off track", "jumped strand", "false bar (early spin)",
                "false bar (early stop)", "missed turnaround bar", "missed start bar", "timeout",
                "reversed"]

# log columns
L_T, L_X, L_Y, L_PSI, L_S, L_ERR, L_LEFT, L_RIGHT, L_V, L_SEC, L_PEN, L_MAXN, L_LAT, L_UP = range(14)
NL = 14

MASK32 = 0xFFFFFFFF
G = 9.81


# ======================================================================================
# Physics
# ======================================================================================
# state S: 0 X, 1 Y, 2 psi, 3 u, 4 v, 5 r, 6 wL, 7 wR, 8 thL, 9 thR, 10 ax, 11 ay, 12 Vterm
# run params RP: 0 gL, 1 gR, 2 rwL, 3 rwR, 4 mu, 5 caster_mu, 6 Jrot, 7 Voc


@njit(cache=True, fastmath=True)
def _tire(N, vx, vy, Vw, mu, slide, v0, k):
    """Brush-like combined-slip tire: returns (Fx, Fy) on the car, body frame."""
    sx = Vw - vx
    sy = -vy
    vref = max(abs(vx), abs(Vw))
    den = v0 + k * vref
    snx = sx / den
    sny = sy / den
    sn = math.sqrt(snx * snx + sny * sny)
    if sn < 1e-12 or N <= 0.0:
        return 0.0, 0.0
    q = sn / 4.0
    f = mu * (sn / math.sqrt(1.0 + sn * sn)) * (slide + (1.0 - slide) / (1.0 + q * q))
    F = f * N / sn
    return F * snx, F * sny


@njit(cache=True, fastmath=True)
def phys_step(S, dL, dR, h, P, RP):
    """Advance h seconds with duty dL, dR in [-1, 1] (sign = direction; 0 = brake)."""
    m = P[P_MASS]; Iz = P[P_IZ]; W = P[P_W]; cgb = P[P_CG_BEHIND]; hcg = P[P_CG_H]
    lc = P[P_CASTER_L]
    psi = S[2]; u = S[3]; v = S[4]; r = S[5]; wL = S[6]; wR = S[7]
    gL = RP[0]; gR = RP[1]; rwL = RP[2]; rwR = RP[3]; mu = RP[4]; cmu = RP[5]; J = RP[6]; Voc = RP[7]
    hw = 0.5 * W
    # contact point velocities (body frame), CG is cgb behind the axle
    vxL = u - r * hw; vyL = v + r * cgb
    vxR = u + r * hw; vyR = v + r * cgb
    vxC = u; vyC = v + r * (cgb - lc)
    # normal loads with load transfer from last step's accelerations
    Nc = m * G * cgb / lc + m * S[10] * hcg / lc
    if Nc < 0.0:
        Nc = 0.0
    if Nc > m * G:
        Nc = m * G
    Nw = m * G - Nc
    dN = m * S[11] * hcg / W
    NL = 0.5 * Nw - dN
    NR = 0.5 * Nw + dN
    if NL < 0.0:
        NL = 0.0
    if NR < 0.0:
        NR = 0.0
    # tires
    FxL, FyL = _tire(NL, vxL, vyL, wL * rwL, mu, P[P_MU_SLIDE], P[P_V0], P[P_SLIPK])
    FxR, FyR = _tire(NR, vxR, vyR, wR * rwR, mu, P[P_MU_SLIDE], P[P_V0], P[P_SLIPK])
    crr = P[P_CRR]
    RrL = -crr * NL * math.tanh(vxL / 0.01)
    RrR = -crr * NR * math.tanh(vxR / 0.01)
    vc = math.sqrt(vxC * vxC + vyC * vyC + 9e-6)
    FcX = -cmu * Nc * vxC / vc
    FcY = -cmu * Nc * vyC / vc
    # motors + battery (averaged PWM, slow decay: PWM off = brake)
    Rm = P[P_R]; ke = P[P_KE]; eta = P[P_ETA]; Rint = P[P_RINT]
    aL = dL * gL; aR = dR * gR
    num = Voc - Rint * (P[P_I0] - (dL * ke * wL + dR * ke * wR) / Rm)
    den = 1.0 + Rint * (dL * aL + dR * aR) / Rm
    V = num / den
    if V < 0.0:
        V = 0.0
    iL = (aL * V - ke * wL) / Rm
    iR = (aR * V - ke * wR) / Rm
    if dL == 0.0:   # PWM 0: DRV8838 slow-decay brake, P_BRAKE = effective strength (1 = ideal short)
        iL *= P[P_BRAKE]
    if dR == 0.0:
        iR *= P[P_BRAKE]
    tL = eta * ke * iL - P[P_COUL] * math.tanh(wL / 0.5) - P[P_VISC] * wL
    tR = eta * ke * iR - P[P_COUL] * math.tanh(wR / 0.5) - P[P_VISC] * wR
    dwL = (tL - FxL * rwL) / J
    dwR = (tR - FxR * rwR) / J
    # chassis
    Fx = FxL + FxR + RrL + RrR + FcX
    Fy = FyL + FyR + FcY
    Mz = cgb * FyL - hw * (FxL + RrL) + cgb * FyR + hw * (FxR + RrR) + (cgb - lc) * FcY
    ax = Fx / m
    ay = Fy / m
    u2 = u + h * (ax + v * r)
    v2 = v + h * (ay - u * r)
    r2 = r + h * Mz / Iz
    wL2 = wL + h * dwL
    wR2 = wR + h * dwR
    c = math.cos(psi); s = math.sin(psi)
    S[0] += h * (u2 * c - v2 * s)
    S[1] += h * (u2 * s + v2 * c)
    S[2] = psi + h * r2
    S[3] = u2; S[4] = v2; S[5] = r2; S[6] = wL2; S[7] = wR2
    S[8] += h * wL2
    S[9] += h * wR2
    S[10] = ax; S[11] = ay; S[12] = V


@njit(cache=True, fastmath=True)
def advance(S, dL, dR, t, t_end, P, RP):
    dt = P[P_DT]
    while t < t_end - 1e-12:
        h = min(dt, t_end - t)
        phys_step(S, dL, dR, h, P, RP)
        t += h
    return t_end


# ======================================================================================
# Sensors
# ======================================================================================
@njit(cache=True, fastmath=True)
def _gray(gmap, res, x_mm, y_mm, H_mm):
    """Bilinear lookup of the blurred gray map at page mm (y up). Outside = white."""
    col = x_mm / res - 0.5
    row = (H_mm - y_mm) / res - 0.5
    c0 = int(math.floor(col)); r0 = int(math.floor(row))
    if c0 < 0 or r0 < 0 or c0 + 1 >= gmap.shape[1] or r0 + 1 >= gmap.shape[0]:
        return 1.0
    fc = col - c0; fr = row - r0
    g00 = gmap[r0, c0]; g01 = gmap[r0, c0 + 1]; g10 = gmap[r0 + 1, c0]; g11 = gmap[r0 + 1, c0 + 1]
    g = (g00 * (1 - fc) + g01 * fc) * (1 - fr) + (g10 * (1 - fc) + g11 * fc) * fr
    return g / 255.0


@njit(cache=True, fastmath=True)
def array_point(S, P, lat_m):
    """World position of a point on the sensor array, lat_m to the left of its center."""
    c = math.cos(S[2]); s = math.sin(S[2])
    ax = S[0] + P[P_CG_BEHIND] * c
    ay = S[1] + P[P_CG_BEHIND] * s
    fwd = P[P_AHEAD]
    lat = P[P_LATOFF] + lat_m
    return ax + fwd * c - lat * s, ay + fwd * s + lat * c


@njit(cache=True, fastmath=True)
def read_raw(S, P, SA, SB, rb_run, tshift, trefl, gmap, raw):
    """ECE3_read_IR: all 8 lines discharge in parallel; raw = discharge time in us, capped at
    the 2500 us timeout (the library never exits the loop early)."""
    scale = P[P_SCALE]
    res = P[P_GMAP_RES]
    Hmm = P[P_PAGE_H]
    tw = P[P_TILEW]; th = P[P_TILEH]
    nty = tshift.shape[0]; ntx = tshift.shape[1]
    q = P[P_QUANT]
    for i in range(8):
        lat = (i - 3.5) * P[P_PITCH]          # sensor 0 = rightmost (negative y)
        wx, wy = array_point(S, P, lat)
        x = wx * 1000.0 / scale
        y = wy * 1000.0 / scale
        ix = int(math.floor(x / tw)); iy = int(math.floor((Hmm - y) / th))
        if ix < 0: ix = 0
        if iy < 0: iy = 0
        if ix >= ntx: ix = ntx - 1
        if iy >= nty: iy = nty - 1
        x -= tshift[iy, ix, 0]
        y -= tshift[iy, ix, 1]
        g = _gray(gmap, res, x, y, Hmm)
        rb = SB[i] + rb_run + trefl[iy, ix]
        R = rb + (1.0 - rb) * g
        t = SA[i] / (R + P[P_AMB])
        t *= 1.0 + P[P_NOISE_REL] * P[P_VAR] * np.random.randn()
        t += P[P_NOISE_ABS] * P[P_VAR] * np.random.randn()
        if q > 0:
            t = math.ceil(t / q - np.random.random()) * q
        if t < 0.0:
            t = 0.0
        if t >= P[P_TIMEOUT_US]:
            t = P[P_TIMEOUT_US]
        raw[i] = int(t)


# ======================================================================================
# Track progress (simulator-side truth, not visible to the firmware)
# ======================================================================================
@njit(cache=True, fastmath=True)
def local_nearest(C, idx, px, py, win):
    n = C.shape[0]
    lo = max(0, idx - win); hi = min(n - 1, idx + win)
    best = 1e18; bi = idx
    for j in range(lo, hi + 1):
        dx = C[j, 0] - px; dy = C[j, 1] - py
        d = dx * dx + dy * dy
        if d < best:
            best = d; bi = j
    return bi, math.sqrt(best)


@njit(cache=True, fastmath=True)
def global_nearest_excl(C, idx, px, py, excl):
    n = C.shape[0]
    best = 1e18; bi = -1
    for j in range(0, n, 2):
        if abs(j - idx) < excl:
            continue
        dx = C[j, 0] - px; dy = C[j, 1] - py
        d = dx * dx + dy * dy
        if d < best:
            best = d; bi = j
    return bi, math.sqrt(best)


@njit(cache=True)
def _trunc_div(a, b):
    # C integer division (truncates toward zero)
    if a >= 0:
        return a // b
    return -((-a) // b)


@njit(cache=True)
def _cint(x):
    # (int) cast of a float in C: truncation toward zero
    return int(x)


@njit(cache=True)
def _constrain(x, lo, hi):
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x


@njit(cache=True, fastmath=True)
def _pwm_to_duty(speed, P):
    """setMotor(): constrain(speed, -255, 255), DIR = sign, analogWrite(|speed|)."""
    sp = _constrain(speed, -255, 255)
    a = abs(sp)
    db = P[P_DEADBAND]
    if a <= db:
        return 0.0
    d = a / 255.0
    return d if sp >= 0 else -d


# ======================================================================================
# Run randomization
# ======================================================================================
@njit(cache=True)
def make_run(P, seed, tshift, trefl):
    """Draw this run's random car/track parameters. Returns RP and (rb_run, clock, s0, lat, dpsi)."""
    np.random.seed(seed)
    var = P[P_VAR]
    RP = np.zeros(8)
    RP[0] = 1.0 + var * P[P_MISMATCH] * np.random.randn()
    RP[1] = 1.0 + var * P[P_MISMATCH] * np.random.randn()
    RP[2] = 0.5 * P[P_RW] * 2 * (1.0 + var * P[P_WHEEL_STD] * np.random.randn())
    RP[3] = 0.5 * P[P_RW] * 2 * (1.0 + var * P[P_WHEEL_STD] * np.random.randn())
    RP[4] = P[P_MU] * max(0.3, 1.0 + var * P[P_MU_STD] * np.random.randn())
    RP[5] = P[P_CASTER_MU] * max(0.1, 1.0 + var * P[P_CASTER_MU_STD] * np.random.randn())
    RP[6] = P[P_JROT] * max(0.5, 1.0 + var * P[P_JROT_STD] * np.random.randn())
    vmid = 0.5 * (P[P_VMIN] + P[P_VMAX])
    RP[7] = vmid + var * (P[P_VMAX] - P[P_VMIN]) * (np.random.random() - 0.5)
    rb_run = var * P[P_REFL_VAR] * np.random.randn()
    for a in range(tshift.shape[0]):
        for b in range(tshift.shape[1]):
            tshift[a, b, 0] = var * P[P_TILESHIFT] * np.random.randn()
            tshift[a, b, 1] = var * P[P_TILESHIFT] * np.random.randn()
            trefl[a, b] = var * 0.5 * P[P_REFL_VAR] * np.random.randn()
    clock = 1.0 + var * P[P_CLOCK_ERR] * np.random.randn()
    s0 = P[P_S0] + var * P[P_S0_STD] * np.random.randn()
    lat = var * P[P_LAT_STD] * np.random.randn()
    dpsi = var * P[P_HEAD_STD] * np.random.randn() * math.pi / 180.0
    return RP, rb_run, clock, s0, lat, dpsi


# ======================================================================================
# Main simulation: line_follower_split.ino
# ======================================================================================
MODE_TRACKING = 2
MODE_TURNING = 3
MODE_STOPPED = 4


@njit(cache=True, fastmath=True)
def simulate(P, F, SA, SB, CAL, gmap, center_mm, seed, log, log_on):
    """One run from power-on to stop. Returns a result vector (R_* indices).

    `log` (n x NL) is filled at every PD update when log_on; the row count used is
    returned in res[NR-1]."""
    res = np.zeros(NR)
    res[R_TCROSS_OUT] = -1.0; res[R_TCROSS_RET] = -1.0
    res[R_RISK_OUT_MS] = -1.0; res[R_RISK_RET_MS] = -1.0
    res[R_RISK_OUT_S] = -1.0; res[R_RISK_RET_S] = -1.0
    nlog = 0
    scale = P[P_SCALE]
    # centerline in world metres
    N = center_mm.shape[0]
    C = np.empty((N, 2))
    for j in range(N):
        C[j, 0] = center_mm[j, 0] * scale / 1000.0
        C[j, 1] = center_mm[j, 1] * scale / 1000.0
    # arc length per index (resampled at 1 mm page spacing)
    ds = math.hypot(C[1, 0] - C[0, 0], C[1, 1] - C[0, 1])
    L = ds * (N - 1)
    s_bar_turn = L + 0.0095 * scale     # bar center ~ half a bar width past the line end
    s_bar_start = 0.0

    nty = int(math.ceil(P[P_PAGE_H] / P[P_TILEH])) + 1
    ntx = int(math.ceil(800.0 / P[P_TILEW])) + 1
    tshift = np.zeros((nty, ntx, 2))
    trefl = np.zeros((nty, ntx))
    RP, rb_run, clock, s0, lat0, dpsi0 = make_run(P, seed, tshift, trefl)
    res[R_VBAT] = RP[7]

    # ---- initial pose: sensor array on the line at s0, axle behind it ----
    j0 = int(min(max(s0 / ds, 0.0), N - 2))
    tx = C[j0 + 1, 0] - C[j0, 0]; ty = C[j0 + 1, 1] - C[j0, 1]
    psi = math.atan2(ty, tx) + dpsi0
    ax0 = C[j0, 0] + (s0 - j0 * ds) * tx / ds
    ay0 = C[j0, 1] + (s0 - j0 * ds) * ty / ds
    # lateral placement error of the array
    ax0 += -lat0 * math.sin(psi); ay0 += lat0 * math.cos(psi)
    S = np.zeros(13)
    c = math.cos(psi); s = math.sin(psi)
    S[0] = ax0 - (P[P_AHEAD] + P[P_CG_BEHIND]) * c
    S[1] = ay0 - (P[P_AHEAD] + P[P_CG_BEHIND]) * s
    S[2] = psi

    var = P[P_VAR]
    read_us = P[P_READ_US]
    # firmware clock: millis/micros run at `clock` x real time
    raw = np.zeros(8, np.int64)
    norm = np.zeros(8, np.int64)
    barSeenMs = np.zeros(8, np.int64)        # globals start at 0
    W8 = np.array([3500, 2500, 1500, 500, -500, -1500, -2500, -3500])
    minV = CAL[0:8]; maxV = CAL[8:16]

    # firmware state
    prevError = 0.0; lastValidError = 0.0; dFilt = 0.0; penalty = 0.0
    crossbarCount = 0; lastLoopUs = 0; trackStartMs = 0; returning = False
    turnStartMs = 0; outLegMs = 0; splitRetMs = int(F[F_SPLIT_RET]); lineLost = False; lostSinceMs = 0
    peak0 = 0; peak1 = 0
    early = int(F[F_EARLY]) & MASK32          # const unsigned long RET_SPLIT_EARLY_MS
    split_out = int(F[F_SPLIT_OUT])
    maxNorm = 0; barCount = 0
    dL = 0.0; dR = 0.0
    t = 0.0
    tmax = P[P_TMAX]

    # ---- WAIT: motors off until millis() >= START_DELAY_MS (car at rest) ----
    t = F[F_START_DELAY] / 1000.0 / clock
    # sim-side progress tracking
    idx = j0
    maxidx = j0; minidx = N - 1
    lost_t = 0.0; off_t = 0.0; jump_t = 0.0
    status = 0
    half2_prev = False; sec = 0
    t_track0 = 0.0

    # =============== ARMED: armedStep() ===============
    lastValidError = 0.0
    ms_now = int(t * clock * 1000.0)
    for i in range(8):
        barSeenMs[i] = (ms_now - 1000) & MASK32
    lineLost = False; crossbarCount = 0
    # prevError = readLine()  (a full read with the motors off)
    t_r = t
    t = advance(S, dL, dR, t, t_r + P[P_READ_SAMPLE_US] * 1e-6, P, RP)
    read_raw(S, P, SA, SB, rb_run, tshift, trefl, gmap, raw)
    t = advance(S, dL, dR, t, t_r + read_us * (1 + var * P[P_JITTER] * np.random.randn()) * 1e-6, P, RP)
    # ---- readLine() body (inlined below as a closure-free block) ----
    nowMs = int(t * clock * 1000.0)
    ws = 0; tot = 0; maxNorm = 0; barCount = 0
    for i in range(8):
        rng = maxV[i] - minV[i]
        v_ = _trunc_div((raw[i] - minV[i]) * 1000, rng)
        nv = _constrain(v_, 0, 1000)
        norm[i] = nv
        ws += W8[i] * nv; tot += nv
        if nv > maxNorm: maxNorm = nv
        if nv > F[F_BAR_THR]: barSeenMs[i] = nowMs
        if ((nowMs - barSeenMs[i]) & MASK32) <= F[F_BAR_WIN]: barCount += 1
    if maxNorm < F[F_LOST_THR]:
        err = 3500.0 if lastValidError >= 0 else -3500.0
    else:
        lastValidError = F[F_ERRSIGN] * ws / tot
        err = lastValidError
    prevError = err
    dFilt = 0.0; penalty = 0.0
    trackStartMs = int(t * clock * 1000.0)
    t_track0 = t
    lastLoopUs = int(t * clock * 1e6)
    mode = MODE_TRACKING
    t_spin_start = 0.0; psi_spin0 = 0.0; spin_cut_done = False; t_cut = 0.0
    encL0 = 0.0; encR0 = 0.0
    t_ret0 = 0.0
    lat_max = 0.0; lost_max = 0.0

    while True:
        if t - t_track0 > tmax:
            status = 8
            break
        if mode == MODE_TRACKING:
            # ---------------- trackingStep(): readLine() ----------------
            t_r = t + P[P_OVERHEAD_US] * 1e-6
            t = advance(S, dL, dR, t, t_r + P[P_READ_SAMPLE_US] * 1e-6, P, RP)
            read_raw(S, P, SA, SB, rb_run, tshift, trefl, gmap, raw)
            t = advance(S, dL, dR, t, t_r + read_us * (1 + var * P[P_JITTER] * np.random.randn()) * 1e-6, P, RP)
            nowMs = int(t * clock * 1000.0)
            ws = 0; tot = 0; maxNorm = 0; barCount = 0
            for i in range(8):
                rng = maxV[i] - minV[i]
                v_ = _trunc_div((raw[i] - minV[i]) * 1000, rng)
                nv = _constrain(v_, 0, 1000)
                norm[i] = nv
                ws += W8[i] * nv; tot += nv
                if nv > maxNorm: maxNorm = nv
                if nv > F[F_BAR_THR]: barSeenMs[i] = nowMs
                if ((nowMs - barSeenMs[i]) & MASK32) <= F[F_BAR_WIN]: barCount += 1
            if maxNorm < F[F_LOST_THR]:
                err = 3500.0 if lastValidError >= 0 else -3500.0
            else:
                lastValidError = F[F_ERRSIGN] * ws / tot
                err = lastValidError

            # ---------- simulator-side truth: progress, failures ----------
            px, py = array_point(S, P, 0.0)
            idx, dloc = local_nearest(C, idx, px, py, 60)
            s_now = idx * ds
            dt_r = read_us * 1e-6
            if dloc > lat_max:
                lat_max = dloc
            if not returning:
                if idx > maxidx: maxidx = idx
                if idx < maxidx - 300 and P[P_NOFAIL] == 0: status = 9
                if res[R_TCROSS_OUT] < 0 and s_now >= F[F_S_OUT] * scale:
                    res[R_TCROSS_OUT] = nowMs - trackStartMs
            else:
                if idx < minidx: minidx = idx
                if idx > minidx + 300 and P[P_NOFAIL] == 0: status = 9
                if res[R_TCROSS_RET] < 0 and s_now <= F[F_S_RET] * scale:
                    res[R_TCROSS_RET] = nowMs - trackStartMs
            if maxNorm < F[F_LOST_THR]:
                lost_t += dt_r
                if lost_t > lost_max: lost_max = lost_t
            else:
                lost_t = 0.0
            if dloc > P[P_OFFLINE]:
                off_t += dt_r
            else:
                off_t = 0.0
            if dloc > 0.025 * scale:
                gj, gd = global_nearest_excl(C, idx, px, py, 150)
                if gj >= 0 and gd < 0.012 * scale and gd < dloc:
                    jump_t += dt_r
                else:
                    jump_t = 0.0
            else:
                jump_t = 0.0
            # false-bar risk bookkeeping: >= CROSSBAR_SENSORS on the bar away from a real bar
            legms = (nowMs - trackStartMs) & MASK32
            near_bar = (s_now > L - 0.06 * scale) if not returning else (s_now < 0.06 * scale)
            # the bar the leg started from (start bar / turnaround bar) is not a false-bar risk
            near_from = (s_now < 0.12 * scale) if not returning else (s_now > L - 0.12 * scale)
            if barCount >= F[F_CB_SENSORS] and not near_bar and not near_from:
                if not returning:
                    res[R_RISK_OUT_MS] = legms; res[R_RISK_OUT_S] = s_now; res[R_RISK_OUT_N] += 1
                else:
                    res[R_RISK_RET_MS] = legms; res[R_RISK_RET_S] = s_now; res[R_RISK_RET_N] += 1
            if barCount >= F[F_CB_SENSORS] and near_bar:
                if not returning:
                    if res[R_BAR_OUT_MS] == 0: res[R_BAR_OUT_MS] = legms
                else:
                    if res[R_BAR_RET_MS] == 0: res[R_BAR_RET_MS] = legms
            if status == 0 and P[P_NOFAIL] == 0:
                if lost_t > P[P_LOST_S]: status = 1
                elif off_t > P[P_LOST_S] or dloc > 3 * P[P_OFFLINE]: status = 2
                elif jump_t > 0.15: status = 3
            if status != 0:
                if status == 1 or status == 2 or status == 3:
                    if (not returning) and idx > N - 1 - int(0.08 * scale / ds):
                        status = 6
                    elif returning and idx < int(0.08 * scale / ds):
                        status = 7
                res[R_FAIL_S] = s_now
                break

            # ---------------- firmware logic ----------------
            ms = (nowMs - trackStartMs) & MASK32
            if maxNorm < F[F_LOST_THR]:
                if not lineLost:
                    lineLost = True; lostSinceMs = nowMs
            else:
                lineLost = False
            if F[F_ARM_MODE] == 0:
                armed = ms > (F[F_ARM_RET] if returning else F[F_ARM_OUT])
            else:   # simulator-only: arm by position (last F_ARM_POS metres of each leg)
                armed = (s_now < F[F_ARM_POS]) if returning else (s_now > L - F[F_ARM_POS])
            if armed:
                if not returning:
                    if barCount > peak0: peak0 = barCount
                else:
                    if barCount > peak1: peak1 = barCount
                crossbarCount = crossbarCount + 1 if barCount >= F[F_CB_SENSORS] else 0
                barHit = crossbarCount >= F[F_CB_SAMPLES]
                lineEnded = F[F_END_LOST] > 0 and lineLost and ((nowMs - lostSinceMs) & MASK32) >= F[F_END_LOST]
                if barHit or lineEnded:
                    if returning:
                        # stopCar()
                        dL = 0.0; dR = 0.0
                        res[R_S_STOP] = s_now
                        res[R_RETLEG] = ms
                        res[R_TOTAL] = t - t_track0
                        if abs(s_now - s_bar_start) > P[P_BAR_TOL]:
                            status = 5
                        mode = MODE_STOPPED
                        break
                    else:
                        # startTurn()
                        dL = 0.0; dR = 0.0
                        outLegMs = ms
                        res[R_OUTLEG] = ms
                        res[R_S_SPIN] = s_now
                        res[R_ARRIVE_V] = S[3]
                        if abs(s_now - s_bar_turn) > P[P_BAR_TOL]:
                            status = 4
                            res[R_FAIL_S] = s_now
                            break
                        if F[F_AUTO] > 0:
                            thr = (split_out + early) & MASK32
                            if outLegMs > thr:
                                splitRetMs = (outLegMs - split_out - early) & MASK32
                            else:
                                splitRetMs = 0
                        res[R_SPLITRET] = splitRetMs
                        # delay(BAR_PAUSE_MS): blocking, motors braked
                        t = advance(S, dL, dR, t, t + F[F_BAR_PAUSE] / 1000.0 / clock, P, RP)
                        encL0 = S[8]; encR0 = S[9]
                        dL = _pwm_to_duty(-int(F[F_TURN_SPEED]), P)
                        dR = _pwm_to_duty(int(F[F_TURN_SPEED]), P)
                        turnStartMs = int(t * clock * 1000.0)
                        lastLoopUs = int(t * clock * 1e6)
                        psi_spin0 = S[2]
                        t_spin_start = t
                        mode = MODE_TURNING
                        continue
            # ---------------- PD update every LOOP_PERIOD_US ----------------
            now_us = int(t * clock * 1e6)
            if now_us - lastLoopUs < F[F_LOOP_US]:
                continue
            lastLoopUs = now_us
            # onHalf2()
            if F[F_SWITCH_MODE] == 0:
                legMs = (nowMs - trackStartMs) & MASK32
                if not returning:
                    half2 = legMs >= split_out
                else:
                    half2 = legMs < splitRetMs
            else:
                if not returning:
                    half2 = s_now >= F[F_S_OUT] * scale   # S_OUT/S_RET are track positions in PDF metres (scale 1.0)
                else:
                    half2 = s_now > F[F_S_RET] * scale
            if half2:
                tb = F_H2
            elif returning:
                tb = F_RH1
            else:
                tb = F_H1
            if not returning:
                if half2 and not half2_prev and res[R_SWITCH_OUT_S] == 0:
                    res[R_SWITCH_OUT_S] = s_now
            else:
                if (not half2) and half2_prev and res[R_SWITCH_RET_S] == 0:
                    res[R_SWITCH_RET_S] = s_now
            half2_prev = half2
            base = F[tb]; coef = F[tb + 1]; kp = F[tb + 2]; kd = F[tb + 3]
            dFilt = F[F_DALPHA] * (err - prevError) + (1 - F[F_DALPHA]) * dFilt
            prevError = err
            uP = kp * err
            uD = kd * dFilt
            u_ = uP + uD
            target = coef * abs(uP)
            attack = F[F_RET_ATTACK] if (returning and not half2) else F[F_ATTACK]
            penalty += (attack if target > penalty else F[F_RELEASE]) * (target - penalty)
            penalty = _constrain(penalty, 0.0, base - F[F_MINBASE])
            left = _cint(base - penalty + u_)
            right = _cint(base - penalty - u_)
            dL = _pwm_to_duty(left, P)
            dR = _pwm_to_duty(right, P)
            if log_on and nlog < log.shape[0]:
                ax_, ay_ = array_point(S, P, 0.0)
                cc = math.cos(S[2]); ss = math.sin(S[2])
                log[nlog, L_T] = t - t_track0
                log[nlog, L_X] = S[0] + P[P_CG_BEHIND] * cc
                log[nlog, L_Y] = S[1] + P[P_CG_BEHIND] * ss
                log[nlog, L_PSI] = S[2]
                log[nlog, L_S] = s_now
                log[nlog, L_ERR] = err
                log[nlog, L_LEFT] = left
                log[nlog, L_RIGHT] = right
                log[nlog, L_V] = S[3]
                log[nlog, L_SEC] = (3 if half2 else 4) if returning else (1 if half2 else 0)
                log[nlog, L_PEN] = penalty
                log[nlog, L_MAXN] = maxNorm
                log[nlog, L_LAT] = dloc
                log[nlog, L_UP] = uP
                nlog += 1
        elif mode == MODE_TURNING:
            # turningStep(): busy loop, acts the first poll >= LOOP_PERIOD_US after lastLoopUs
            t_next = (lastLoopUs + F[F_LOOP_US]) / 1e6 / clock + 2e-6
            t = advance(S, dL, dR, t, t_next, P, RP)
            lastLoopUs = int(t * clock * 1e6)
            cpr = P[P_CPR]
            cL = int((S[8] - encL0) * cpr / (2 * math.pi))
            cR = int((S[9] - encR0) * cpr / (2 * math.pi))
            turned = (abs(cL) + abs(cR)) // 2
            nowMs = int(t * clock * 1000.0)
            if log_on and nlog < log.shape[0]:
                cc = math.cos(S[2]); ss = math.sin(S[2])
                log[nlog, L_T] = t - t_track0
                log[nlog, L_X] = S[0] + P[P_CG_BEHIND] * cc
                log[nlog, L_Y] = S[1] + P[P_CG_BEHIND] * ss
                log[nlog, L_PSI] = S[2]
                log[nlog, L_S] = idx * ds
                log[nlog, L_SEC] = 2
                log[nlog, L_V] = S[3]
                log[nlog, L_LEFT] = -F[F_TURN_SPEED]
                log[nlog, L_RIGHT] = F[F_TURN_SPEED]
                nlog += 1
            if turned >= F[F_TURN_COUNTS] or ((nowMs - turnStartMs) & MASK32) > F[F_TURN_TIMEOUT]:
                res[R_CUT_COUNTS] = turned
                res[R_SPIN_DEG_CUT] = (S[2] - psi_spin0) * 180 / math.pi
                # finishTurn()
                dL = 0.0; dR = 0.0
                t = advance(S, dL, dR, t, t + F[F_TURN_PAUSE] / 1000.0 / clock, P, RP)
                returning = True
                lastValidError = -1.0
                ms_now = int(t * clock * 1000.0)
                for i in range(8):
                    barSeenMs[i] = (ms_now - 1000) & MASK32
                lineLost = False; crossbarCount = 0
                # prevError = readLine()
                t_r = t
                t = advance(S, dL, dR, t, t_r + P[P_READ_SAMPLE_US] * 1e-6, P, RP)
                read_raw(S, P, SA, SB, rb_run, tshift, trefl, gmap, raw)
                t = advance(S, dL, dR, t, t_r + read_us * (1 + var * P[P_JITTER] * np.random.randn()) * 1e-6, P, RP)
                nowMs = int(t * clock * 1000.0)
                ws = 0; tot = 0; maxNorm = 0; barCount = 0
                for i in range(8):
                    rng = maxV[i] - minV[i]
                    v_ = _trunc_div((raw[i] - minV[i]) * 1000, rng)
                    nv = _constrain(v_, 0, 1000)
                    norm[i] = nv
                    ws += W8[i] * nv; tot += nv
                    if nv > maxNorm: maxNorm = nv
                    if nv > F[F_BAR_THR]: barSeenMs[i] = nowMs
                    if ((nowMs - barSeenMs[i]) & MASK32) <= F[F_BAR_WIN]: barCount += 1
                if maxNorm < F[F_LOST_THR]:
                    err = 3500.0 if lastValidError >= 0 else -3500.0
                else:
                    lastValidError = F[F_ERRSIGN] * ws / tot
                    err = lastValidError
                prevError = err
                dFilt = 0.0; penalty = 0.0
                trackStartMs = int(t * clock * 1000.0)
                lastLoopUs = int(t * clock * 1e6)
                mode = MODE_TRACKING
                half2_prev = True
                t_ret0 = t
                # re-locate progress near the turnaround end
                px, py = array_point(S, P, 0.0)
                idx, dloc = local_nearest(C, N - 1, px, py, 250)
                minidx = idx
                lost_t = 0.0; off_t = 0.0; jump_t = 0.0
                res[R_SPIN_DEG] = (S[2] - psi_spin0) * 180 / math.pi
        else:
            break

    res[R_STATUS] = status
    res[R_PEAK_OUT] = peak0
    res[R_PEAK_RET] = peak1
    res[R_MAXLAT] = lat_max
    res[R_LOST_MAX] = lost_max
    res[NR - 1] = nlog
    if status == 0 and res[R_TOTAL] == 0:
        res[R_STATUS] = 8
    return res


# ======================================================================================
# turn180_test.ino scenario (and variants) for calibrating the spin
# ======================================================================================
@njit(cache=True, fastmath=True)
def spin_test(P, seed, turn_speed, turn_counts, v_init, pause_s, poll_us, coast_s):
    """From the given forward speed (0 = rest, as in turn180_test), optionally brake for
    pause_s, spin left at turn_speed until (|L|+|R|)/2 >= turn_counts (polled every poll_us;
    turn180_test polls continuously), brake, coast_s. Returns (deg at cut, deg final,
    counts at cut, counts final, spin ms)."""
    tshift = np.zeros((2, 2, 2)); trefl = np.zeros((2, 2))
    RP, rb_run, clock, s0, lat, dpsi = make_run(P, seed, tshift, trefl)
    S = np.zeros(13)
    S[3] = v_init
    S[6] = v_init / RP[2]; S[7] = v_init / RP[3]
    t = 0.0
    if pause_s > 0:
        t = advance(S, 0.0, 0.0, t, t + pause_s, P, RP)
    eL = S[8]; eR = S[9]; psi0 = S[2]
    dL = -turn_speed / 255.0; dR = turn_speed / 255.0
    t0 = t
    cpr = P[P_CPR]
    while True:
        t = advance(S, dL, dR, t, t + poll_us * 1e-6, P, RP)
        cL = int((S[8] - eL) * cpr / (2 * math.pi)); cR = int((S[9] - eR) * cpr / (2 * math.pi))
        if (abs(cL) + abs(cR)) // 2 >= turn_counts or t - t0 > 4.0:
            break
    cut_deg = (S[2] - psi0) * 180 / math.pi
    cut_cnt = (abs(cL) + abs(cR)) // 2
    ms = (t - t0) * 1000
    t = advance(S, 0.0, 0.0, t, t + coast_s, P, RP)
    cL = int((S[8] - eL) * cpr / (2 * math.pi)); cR = int((S[9] - eR) * cpr / (2 * math.pi))
    return cut_deg, (S[2] - psi0) * 180 / math.pi, cut_cnt, (abs(cL) + abs(cR)) // 2, ms


@njit(cache=True, fastmath=True)
def straight_test(P, seed, pwm, dist_m):
    """Drive straight from rest at fixed PWM (no steering). Returns (time to dist_m,
    time to 95 % of final speed, final speed)."""
    tshift = np.zeros((2, 2, 2)); trefl = np.zeros((2, 2))
    RP, rb_run, clock, s0, lat, dpsi = make_run(P, seed, tshift, trefl)
    S = np.zeros(13)
    d = pwm / 255.0
    t = 0.0
    t_dist = -1.0
    vs = np.zeros(4000)
    k = 0
    while t < 4.0:
        t = advance(S, d, d, t, t + 0.001, P, RP)
        if k < 4000:
            vs[k] = S[3]
            k += 1
        if t_dist < 0 and math.hypot(S[0], S[1]) >= dist_m:
            t_dist = t
    vf = vs[k - 1]
    t95 = -1.0
    for i in range(k):
        if vs[i] >= 0.95 * vf:
            t95 = (i + 1) * 0.001
            break
    return t_dist, t95, vf
