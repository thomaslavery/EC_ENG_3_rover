"""Build the track model from COTA_TRACK.pdf.

Run once:  python -m sim.trackgen
Writes sim/track/track_base.npz:
  gray     uint8 [H, W]  page rendered at 20 px/mm and box-averaged to 4 px/mm (255 = white)
  res_mm   mm per pixel of `gray` (0.25)
  center   float64 [N, 2] centerline, 1 mm spacing, page mm, y UP (x right)
  bars     start / turnaround bar polygons (page mm, y up)
  labels   T1..T16 label positions and their arc length on the centerline

Coordinates are "page mm": 1 PDF point = 25.4/72 mm (the PDF at 100 % print scale).
The real printed scale is config `track.scale` (applied in the simulator, not here).
"""
from __future__ import annotations

import os
import numpy as np
import pymupdf as fitz
from scipy.ndimage import gaussian_filter1d, map_coordinates

HERE = os.path.dirname(os.path.abspath(__file__))
PDF = os.path.join(HERE, "track", "COTA_TRACK.pdf")
OUT = os.path.join(HERE, "track", "track_base.npz")

PT_MM = 25.4 / 72.0
RENDER_PX_PER_MM = 20      # rasterize at 20 px/mm (prompt: >= 20)
STORE_PX_PER_MM = 4        # then box-average 5x5 -> 0.25 mm pixels (sensor footprint is mm-size)

# Vector bars, from the PDF drawing list (points, y down)
START_BAR_PT = [(114.378, 4700.381), (545.329, 4670.249), (549.099, 4724.107), (118.148, 4754.239)]
TURN_BAR_PT = [(648.765, 4625.688), (694.573, 4597.058), (923.499, 4963.436), (877.691, 4992.038)]


def render_gray():
    doc = fitz.open(PDF)
    page = doc[0]
    W_pt, H_pt = page.rect.width, page.rect.height
    f = RENDER_PX_PER_MM // STORE_PX_PER_MM
    W = int(round(W_pt * PT_MM * STORE_PX_PER_MM))
    H = int(round(H_pt * PT_MM * STORE_PX_PER_MM))
    out = np.full((H, W), 255, np.uint8)
    tile_px = 4000                                   # store pixels per tile (at render res: x5)
    tile_pt = tile_px / STORE_PX_PER_MM / PT_MM
    zoom = RENDER_PX_PER_MM * PT_MM                 # render px per point
    for ty in range(0, H, tile_px // 4):
        for tx in range(0, W, tile_px // 4):
            h = min(tile_px // 4, H - ty)
            w = min(tile_px // 4, W - tx)
            x0 = tx / STORE_PX_PER_MM / PT_MM
            y0 = ty / STORE_PX_PER_MM / PT_MM
            clip = fitz.Rect(x0, y0, x0 + w / STORE_PX_PER_MM / PT_MM, y0 + h / STORE_PX_PER_MM / PT_MM)
            pix = page.get_pixmap(matrix=fitz.Matrix(zoom, zoom), clip=clip, colorspace=fitz.csGRAY, alpha=False)
            a = np.frombuffer(pix.samples, np.uint8).reshape(pix.height, pix.stride)[:, : pix.width].astype(np.float32)
            hh, ww = (a.shape[0] // f), (a.shape[1] // f)
            a = a[: hh * f, : ww * f].reshape(hh, f, ww, f).mean(axis=(1, 3))
            hh, ww = min(hh, h), min(ww, w)
            out[ty:ty + hh, tx:tx + ww] = np.clip(np.round(a[:hh, :ww]), 0, 255).astype(np.uint8)
    del tile_pt
    return out, W_pt * PT_MM, H_pt * PT_MM


def pt_to_mm_up(pts, H_mm):
    p = np.asarray(pts, float) * PT_MM
    return np.column_stack([p[:, 0], H_mm - p[:, 1]])


def trace_centerline(gray, res, H_mm, start_xy, start_dir, end_poly, step=0.5):
    """March along the black core: step forward, re-center on the darkness centroid of a
    cross-section, stop inside the turnaround bar polygon."""
    dark = 1.0 - gray.astype(np.float32) / 255.0

    def sample(xs, ys):  # page mm (y up) -> darkness
        col = xs / res - 0.5
        row = (H_mm - ys) / res - 0.5
        return map_coordinates(dark, [row, col], order=1, mode="constant", cval=0.0)

    from matplotlib.path import Path
    endp = Path(end_poly)
    p = np.array(start_xy, float)
    d = np.array(start_dir, float); d /= np.linalg.norm(d)
    pts = [p.copy()]
    offs = np.arange(-5.0, 5.01, 0.125)
    for _ in range(20000):
        q = p + d * step
        n = np.array([-d[1], d[0]])
        xs = q[0] + offs * n[0]
        ys = q[1] + offs * n[1]
        v = sample(xs, ys)
        w = np.clip(v - 0.6, 0, None)          # black core only (halo greys are < 0.6 dark)
        if w.sum() < 1e-6:
            raise RuntimeError(f"lost the line while tracing at {q}")
        c = (w * offs).sum() / w.sum()
        q = q + 0.5 * c * n                    # partial re-centering keeps the trace smooth
        nd = q - p; nd /= np.linalg.norm(nd)
        d = 0.6 * d + 0.4 * nd; d /= np.linalg.norm(d)
        p = q
        pts.append(p.copy())
        if endp.contains_point(p):
            break
    else:
        raise RuntimeError("trace did not reach the turnaround bar")
    return np.array(pts)


def resample(pts, ds=1.0, smooth_mm=1.5):
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    n = int(s[-1] / ds) + 1
    si = np.linspace(0, s[-1], n)
    x = np.interp(si, s, pts[:, 0]); y = np.interp(si, s, pts[:, 1])
    sig = smooth_mm / (si[1] - si[0])
    x = gaussian_filter1d(x, sig, mode="nearest"); y = gaussian_filter1d(y, sig, mode="nearest")
    # re-parameterize after smoothing
    seg = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0], np.cumsum(seg)])
    n = int(s[-1] / ds) + 1
    si = np.linspace(0, s[-1], n)
    return np.column_stack([np.interp(si, s, x), np.interp(si, s, y)])


def main():
    print("rendering PDF at 20 px/mm ...")
    gray, W_mm, H_mm = render_gray()
    res = 1.0 / STORE_PX_PER_MM
    start_bar = pt_to_mm_up(START_BAR_PT, H_mm)
    turn_bar = pt_to_mm_up(TURN_BAR_PT, H_mm)

    # The start line: vector strokes at x ~ 321-329 pt, from the bar (y 4722 pt) upward.
    # Begin on the start bar's centerline, pointing up the page.
    sb_c = start_bar.mean(axis=0)
    # find the line x near the bar: scan a row 15 mm above the bar center
    y_scan = sb_c[1] + 15.0
    xs = np.arange(sb_c[0] - 60, sb_c[0] + 60, 0.125)
    col = xs / res - 0.5; row = np.full_like(xs, (H_mm - y_scan) / res - 0.5)
    dark = 1 - map_coordinates(gray.astype(np.float32), [row, col], order=1) / 255
    w = np.clip(dark - 0.6, 0, None)
    x_line = (w * xs).sum() / w.sum()
    # start point on the bar's long axis
    e = start_bar[1] - start_bar[0]; e /= np.linalg.norm(e)
    mid_lo = (start_bar[0] + start_bar[3]) / 2; mid_hi = (start_bar[1] + start_bar[2]) / 2
    ax = mid_hi - mid_lo; ax /= np.linalg.norm(ax)
    t = (x_line - mid_lo[0]) / ax[0]
    p0 = mid_lo + t * ax
    print(f"start point on bar axis {p0}, line x {x_line:.1f} mm")
    raw = trace_centerline(gray, res, H_mm, p0, (0.0, 1.0), turn_bar)
    # The first few mm are the tracer settling onto the line: replace them with the straight
    # start line (fit over 25..70 mm), extended back to the start bar's long axis.
    seg = np.linalg.norm(np.diff(raw, axis=0), axis=1)
    s_raw = np.concatenate([[0], np.cumsum(seg)])
    sel = (s_raw > 25) & (s_raw < 70)
    q = raw[sel]
    qm = q.mean(axis=0)
    dvec = np.linalg.svd(q - qm)[2][0]
    if dvec[1] < 0:
        dvec = -dvec
    # intersection with the bar axis: mid_lo + t*ax = qm + u*dvec
    A = np.column_stack([ax, -dvec])
    tt, uu = np.linalg.solve(A, qm - mid_lo)
    p_start = qm + uu * dvec
    keep = raw[s_raw > 30]
    n_new = int(np.linalg.norm(keep[0] - p_start) / 0.5)
    lead = p_start + np.outer(np.linspace(0, 1, n_new, endpoint=False), keep[0] - p_start)
    raw = np.vstack([lead, keep])
    center = resample(raw)
    print(f"start line direction {np.degrees(np.arctan2(dvec[1], dvec[0])):.1f} deg, start {p_start}")
    # last point: project to the turnaround bar's long axis
    L = np.hypot(*np.diff(center, axis=0).T).sum()
    print(f"centerline length {L:.0f} mm, {len(center)} pts")

    labels = {}
    doc = fitz.open(PDF)
    for b in doc[0].get_text("dict")["blocks"]:
        for l in b.get("lines", []):
            for sp in l["spans"]:
                tx = sp["text"].strip()
                if tx.startswith("T") and tx[1:].isdigit():
                    bb = sp["bbox"]
                    c = pt_to_mm_up([((bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2)], H_mm)[0]
                    i = int(np.argmin(np.hypot(center[:, 0] - c[0], center[:, 1] - c[1])))
                    labels[tx] = (c[0], c[1], float(i))  # index == s in mm (1 mm spacing)
    names = sorted(labels, key=lambda k: int(k[1:]))
    np.savez_compressed(
        OUT, gray=gray, res_mm=res, W_mm=W_mm, H_mm=H_mm, center=center,
        start_bar=start_bar, turn_bar=turn_bar,
        label_names=np.array(names), label_xy=np.array([labels[k][:2] for k in names]),
        label_s=np.array([labels[k][2] for k in names]),
    )
    for k in names:
        print(f"  {k:4s} s = {labels[k][2]:7.0f} mm")
    print("wrote", OUT)


if __name__ == "__main__":
    main()
