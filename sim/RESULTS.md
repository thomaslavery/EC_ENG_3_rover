# Simulator results: COTA track, `line_follower_split.ino`

All numbers come from the simulator in this folder (see [README.md](README.md)). Its absolute speed is
calibrated on **one** real number, the ~26 s round trip of the current sketch. Treat the predicted
times as estimates and the ranking as the useful part. Test on the car before trusting any of it.

**What changed in this version.** The IR array was measured from the Pololu underside photo at
**22 mm** ahead of the axle (29 px × 0.76 mm/px, ±3 mm). Before, it was a fitted 41 mm. The car's
dynamics were refit around the measured value (section 3), and the scale-robust GA was rerun on the
refit car. The previous results are kept as `out/v3_ahead41_*` (including `v3_ahead41_RESULTS.md`).

## 1. Paste into `line_follower_split.ino`

The winner from the scale-robust GA on the refit car (`out/pick.json`, finalist 1).
`PENALTY_ATTACK = 1`, `RET_HALF1_PENALTY_ATTACK = 1.0` and `PENALTY_RELEASE = 0.03` stay as they
are, and so does the spin (255 PWM / 280 counts, `BAR_PAUSE_MS` 50).

```cpp
//                       baseSpeed  penaltyCoef  kp     kd
const Tuning HALF1     = { 299,       0.50,        0.080, 0.47 };  // start bar -> middle
const Tuning HALF2     = { 300,       0.55,        0.072, 0.60 };  // middle -> end bar
const Tuning RET_HALF1 = { 300,       0.65,        0.080, 0.47 };

const unsigned long SPLIT_OUT_MS = 5430;
const long RET_SPLIT_EARLY_MS = -1990;   // negative: declare it long (see below)
const unsigned long BAR_ARM_OUT_MS = 7600;
const unsigned long BAR_ARM_RET_MS = 7600;
```

- **RET_SPLIT_EARLY_MS is negative.** The return stays on HALF2 about 2 s *longer* than the
  outbound HALF2 time. With `long`, the sketch's `SPLIT_OUT_MS + RET_SPLIT_EARLY_MS` and
  `outLegMs - SPLIT_OUT_MS - RET_SPLIT_EARLY_MS` wrap around in unsigned arithmetic and come out
  right (3440 and outLeg − 3440). That only holds while SPLIT_OUT_MS > 1990.
- **baseSpeed above 255 is intentional.** On straights the wheel commands clip at 255 (the sketch's
  `constrain`), so the car runs flat out. The penalty brings it below 255 in corners.
- **Where the switches land.** Outbound, HALF1 runs T1–T6, and HALF2 takes over at 5.4 s (2.5 m
  along the PDF track, between T6 and T7). On the way back, the sketch switches to RET_HALF1 at
  about 6.1 s (out leg 9.5 s − 5430 + 1990). That is 1.5 m from the start, after T6 and before the
  T5–T3 folds, so RET_HALF1 takes the folds home.
- **BAR_ARM 7600 / 7600.** This winner does see 6-sensor "bar" readings away from the bars: about
  0.6 per run outbound, all at one spot between T8 and T9 (2.84 m along the PDF track), at
  6.0 / 6.1 / 6.6 s at scales 1.00 / 1.10 / 1.20. On the return, rarely, near T8 at about 4 s. The fastest legs (1st percentile) reach the bars at 8.7 s
  at scale 1.00. 7600 sits in the middle of that window. Checked with exactly these constants (200
  runs per scale): 99.5 / 100 / 99.5 % at scales 1.00 / 1.10 / 1.20. **The current 10000 / 12000
  would miss the bar with these gains** (legs about 9.5 s). If the car stops or spins early at a
  corner, raise them toward 8400.
- Using the sketch's `110 + x*50` style: 299 = 110 + 3.78*50, 300 = 110 + 3.8*50.

### Predicted result

| | Round trip (timed after the 2 s start delay) | Success |
|---|---|---|
| Current sketch (working tree) | 26.6 s (real: ~26 s) | 100 % |
| Winner, track scale 1.00 / 1.10 / 1.20 | 18.7 / 19.5 / 20.5 s | 99.5 / 100 / 99.5 % |
| Winner, battery 8.4 V (NiMH) | 20.7 s | 100 % |

The predicted gain is about 7 s (−27 %). It comes from:
- higher speed between corners: lower penaltyCoef (0.5–0.65 instead of 1.8–2.1) with higher kp/kd;
- RET_HALF1 being just as fast as the outbound tunings.

See `out/speed_vs_s.png`: the winner is faster almost everywhere except the long straights,
where both sets are already at full speed.

### New winner vs the old winner (41 mm model)

The old pasted constants (HALF1 272/0.50/0.070/0.37, HALF2 300/0.55/0.079/0.60, RET_HALF1
298/0.70/0.077/0.51, SPLIT 2280, EARLY 1660, ARM 8500/8600) run on both car models, 150 runs each
(`out/compare_old_new.json`):

| Car model | Scale | Current sketch | Old winner | New winner (ARM 8400 here) |
|---|---|---|---|---|
| **New (22 mm, refit)** | 1.00 | 25.9 s, 81 % | 18.73 s, 99.3 % | 18.66 s, 100 % |
| | 1.10 | 26.5 s, 100 % | 19.53 s, 100 % | 19.47 s, 100 % |
| | 1.20 | 27.5 s, 100 % | 20.52 s, 100 % | 20.47 s, 100 % |
| Old (41 mm) | 1.00 | 25.6 s, 75 % | 19.85 s, 98.7 % | 19.83 s, 95.3 % |
| | 1.10 | 26.5 s, 99 % | 20.74 s, 98.7 % | 20.83 s, 100 % |
| | 1.20 | 27.7 s, 100 % | 21.86 s, 100 % | 21.94 s, 99.3 % |

- **The two winners are equally fast.** The 0.06 s difference is noise. Both gain ~7 s on the
  new car and ~6 s on the old one.
- **The refit car is about 1.2 s faster for the same gains** than the old model. Its motors react
  faster, so the penalty slows it less in the corners. The real gain could be anywhere between the
  two models.
- **The split times look very different but barely matter.** The old winner switches to HALF2 at
  2.3 s (before the T4–T5 folds); the new one at 5.4 s (after T6). With HALF1 and HALF2 this
  aggressive, the GA finds both nearly equivalent. The time-based splits are less sensitive than
  they look.
- **Which to use:** the new winner, because it was found on the measured array position and is
  100 % at every scale on that model. If it fails on the car, try the old winner next: it is the
  same kind of solution found on the other model.

### Alternatives (all ≥ 97 % at every scale; differences between them are within noise)

| # | HALF1 | HALF2 | RET_HALF1 | SPLIT_OUT_MS | RET_SPLIT_EARLY_MS | Time at 1.10 | Worst scale |
|---|---|---|---|---|---|---|---|
| 3 | 300, 0.50, 0.080, 0.46 | 300, 0.65, 0.071, 0.60 | 298, 0.65, 0.080, 0.47 | 5340 | −1970 | 19.59 s | 100 % |
| 2 | 300, 0.50, 0.080, 0.46 | 300, 0.60, 0.074, 0.60 | 289, 0.65, 0.080, 0.53 | 5360 | −1980 | 19.56 s | 99 % |
| 4 | 300, 0.50, 0.080, 0.48 | 300, 0.50, 0.079, 0.60 | 297, 0.60, 0.080, 0.48 | 5820 | −2330 | 19.49 s | 97 % |
| 0 | 300, 0.50, 0.080, 0.46 | 300, 0.50, 0.077, 0.60 | 298, 0.60, 0.080, 0.49 | 5830 | −2400 | 19.51 s | 97 % |

Use the same BAR_ARM (7600 / 7600) for all of them. All five are close variants of one solution.
If the winner fails on the car the same way every time (same corner), the alternatives will
probably fail there too. In that case step back toward the current sketch instead: raise
penaltyCoef (e.g. 1.0) and lower HALF2's baseSpeed.

### Caution: the GA sits on the edges of its search box

Several genes ended at the limits set in the prompt:
- penaltyCoef 0.5 (minimum) for HALF1
- kp 0.080 (maximum) for HALF1 and RET_HALF1
- HALF2 kd 0.6 (maximum)
- baseSpeed 299–300 (maximum)

That is the most aggressive corner of the box, which is also where model errors matter most: how
the tires and the sensor halo behave at the limit. This is the main reason to treat 19.5 s as
optimistic. Widening the box (kp > 0.08, kd > 0.6) would probably find more speed in the sim, with
more model risk.

## 2. How much the time constants depend on the track scale

The gains only care about the shape of the track. The time constants depend on its absolute size.
Here are the winner's constants re-derived at each scale (`out/pick.json`):

| Scale | SPLIT_OUT_MS | RET_SPLIT_EARLY_MS | BAR_ARM out / ret (convert's rule) | Out / return leg |
|---|---|---|---|---|
| 1.00 | 5260 | −1930 | 8000 / 8100 | 9.1 / 9.3 s |
| 1.10 (pasted above) | 5430–5480 | −1990 to −2010 | 8400 / 8500 | 9.5 / 9.7 s |
| 1.20 | 5740 | −2080 | 8900 / 9000 | 10.1 / 10.2 s |

- **The splits move about ±250 ms per ±10 % of scale**, about ±80 mm along the track. The 1.10
  values kept 99–100 % success at 1.00 and 1.20 without re-deriving.
- **BAR_ARM is the one that matters.** It must stay above the last false-bar reading at the largest
  plausible scale (6.6 s) and below the fastest leg at the smallest (8.7 s). Hence 7600 / 7600.
- **Ranking across scales:** the winner ranks 3rd / 2nd / 3rd of 5 at 1.00 / 1.10 / 1.20. Its
  worst-case fitness across scales is the best of the five. All five are within 0.15 s of each
  other at every scale.
- **Below scale 1.00 everything degrades,** the current sketch included (81 % at 1.00, 38 % at
  0.90, mostly "reversed" in the folds). That is why the fit puts the track at 1.10.

## 3. Calibration: what is measured, fitted and assumed

### Anchors from the car

1. Current sketch: ~26 s round trip, timed after the start delay; it completes reliably.
2. turn180_test: 255 PWM, cut at 290 counts from rest → 182°. On the track, a 50 ms brake then
   255 / 280 gives a 180 good enough to finish (~178°).
3. The line looked about one sensor pitch (9.5 mm) wide, with a thin grey edge.
4. Battery at full charge.
5. **New: IR array 22 mm ahead of the axle** (Pololu RSLK MAX underside photo: hub centres
   y ≈ 121 px, QTRX sensors y ≈ 92 px, 70 mm wheel = 92 px → 0.76 mm/px; ±3 mm).

### Why 41 mm was fitted before, and what it was covering for

With the array moved to 22 mm and nothing else changed, the current sketch completed only 35 % of
runs, in 30.3 s instead of 26.5 s. Two separate things went wrong:

1. **Wobble on straights.** Mean |error| on the straights rose from ~220 to ~620. The array's
   lever arm is what turns yaw rate into the sensor error, so the D term sees it as damping.
   Halving the lever arm halves that damping. With the old motor lag (rotor inertia 4e-4 kg m²
   reflected to the wheel), the loop then oscillates and the penalty slows the car everywhere.
2. **The turnaround (23 of 26 failures).** The car travels ~35 mm past bar detection while
   braking, then drifts another ~20 mm during the spin, because it is still rolling. A 41 mm array
   ends up back on the line after the 180. A 22 mm array ends up on the 21 mm-wide end bar, still
   yawing, and follows the bar off the track.

The things the request suspected matter less:
- A wider halo (6 mm): 20 % success.
- A wider sensor footprint (3–4.5 mm): 23–28 %.
- A faster read/PD period: worse, because the sketch's D term is per sample, so a shorter period
  weakens it.

What fixes it is **less motor lag and less braking**, together with a CG closer to the axle.

### Fitted to those anchors (array fixed at 22 mm, thin grey edge kept)

`python -m sim.refit` (pass 1, random search over 8 dynamics parameters) and
`python -m sim.refit --local --tw 0.05` (pass 2, local search including the gearbox losses).
Score: current sketch + history rows 7 and 9 complete, the two real 180s, 26 s. The winner of pass 2
was re-checked with 100 runs: 100 % at 26.6 s (`out/refit_local.json`).

| Parameter | Now (22 mm) | Was (41 mm) |
|---|---|---|
| `motor.rotor_inertia` | 1.6e-4 kg m² | 4.0e-4 |
| `motor.brake_strength` | 0.16 | 0.55 |
| `chassis.yaw_inertia` | 0.9e-3 kg m² | 1.5e-3 |
| `chassis.cg_behind_axle_mm` | 13.6 | 21 |
| `chassis.caster_mu` | 0.084 | 0.06 |
| `tire.mu` / `mu_slide_ratio` / `slip_k` | 1.21 / 0.97 / 0.078 | 1.12 / 0.95 / 0.14 |
| `motor.viscous_Nms` / `coulomb_Nm` | 2.12e-3 / 0.009 | 2.4e-3 / 0.012 |
| `chassis.rolling_resist` | 0.014 | 0.015 |
| `track.scale` | 1.10 (unchanged) | 1.10 |
| `track.halo_mm` / `halo_dark` | 4 mm / 0.7 (unchanged) | 4 mm / 0.7 |

**Results** (`out/calibration.json`):
- **Spin:** 255 / 290 from rest gives 181° (real 182°); 255 / 280 gives 176°.
- **Top speed:** 0.86 m/s at PWM 255 on 9.0 V.
- **Current sketch:** 26.6 s, 100 % at scale 1.10; 26.1 s, 80 % at 1.00; 38 % at 0.90.
- **Folds T3–T5:** the line is lost 3 % of the time (was 21 %). The car pivots 46 % of the time,
  minimum speed 0.13 m/s.
- **History ranking:** Spearman(row, sim time) = −0.95; later rows are faster in the sim, as on the
  car.
  - Rows 1–3 now finish 65–67 %. Their line-seeking spin is approximated as a fixed spin.
  - Row 4 (170 PWM spin) still fails, because slow spins overturn in the sim (170 / 450 → 247°).
- **False bars with the current sketch:** none.

**The spin needs a weak brake.** 280 counts is only ~140° of wheel travel on a 141 mm track. So
the wheels must keep turning ~80 counts after PWM 0 to reach 180°, and the sim spin is nearly
slip-free. The old fit got that coast from a heavy rotor (4e-4) and a medium brake. The new fit
gets it from a lighter rotor (1.6e-4) and a weak brake (0.16). The lighter rotor makes the motors
answer the PD faster, and that is what the 22 mm array needs. A second solution from pass 1 also
fits everything but runs 28 s (rotor inertia 2.4e-4, brake 0.16). The robustness check below
uses it.

**Plausibility:** tire μ 1.21 and yaw inertia 0.9e-3 are within the range of a ~0.43 kg, 165 mm
disc car with silicone tires. Pass-2 sets with μ > 1.3 or yaw inertia < 0.65e-3 were left out on
purpose, though some of them scored slightly better.

### Robustness of the winner (`out/robust.json`, 150 runs each)

| Change | Current sketch | Winner |
|---|---|---|
| Nominal | 26.6 s, 100 % | 19.5 s, 100 % |
| Mass 0.39 kg | 26.5 s, 100 % | 19.6 s, 100 % |
| Battery 8.4 V | 28.1 s, 100 % | 20.7 s, 100 % |
| Array 19 mm (−3) | 27.3 s, 97 % | 20.0 s, 97 % |
| Array 25 mm (+3) | 26.1 s, 100 % | 19.1 s, 100 % |
| Grey edge 3 mm | 28.2 s, 100 % | 20.2 s, 100 % |
| Grey edge 6 mm | 25.9 s, 100 % | 19.2 s, 100 % |
| Pass-1 refit car (slower motors) | 28.1 s, 95 % | 20.8 s, 99 % |

### Assumed, not measured

- Battery fixed at 9.0 V open circuit (6 fresh alkaline AA), sagging under load.
- Mass 0.43 kg (parts estimate without bumpers: 0.385 ± 0.05 kg).
- Wheel track 141 mm, wheel diameter 70 mm, sensor pitch 9.525 mm. The pitch is from the datasheet:
  [Pololu QTRX for Romi/TI-RSLK](https://www.pololu.com/product/3672),
  [Romi chassis](https://www.pololu.com/product/3500).
- Read timing from the ECE3 library: each `ECE3_read_IR` takes ~4.0 ms, not the 2.6 ms in the
  sketch comment, because the dimmable emitters add 300 µs on and 1200 µs off. So the PD runs about
  every 8 ms.
- The grey edge: 4 mm at 0.7 darkness, a thin edge as the user remembers. 3–6 mm all work (table
  above).

## 4. Measurements that would tighten this most

1. **The outbound leg time the sketch prints over Serial** ("outbound leg took … ms") for one run
   of the current sketch. This pins scale × speed directly (sim: 13.2 s).
2. **turn180_test's "at cut" and "stopped" counts.** The sim predicts 290 → about 368 stopped. A
   much lower stopped count would mean tire slip rather than coasting. That changes the brake fit,
   which now matters for where the array lands after the turnaround spin.
3. **Wheel spacing (center to center)** from the same underside photo. A smaller real track width
   would explain the 280-count 180 without coasting.
4. **One printed length** (e.g. the long straight, or the number of sheets). This replaces the
   fitted scale.
5. **The car's mass.**

## 5. Files

- `out/path_winner.png`, `out/path_current.png`: path colored by LED section.
- `out/speed_vs_s.png`, `out/error_vs_time.png`, `out/ga_convergence.png`: speed along the track,
  line error over time, and GA progress.
- `out/ga.json`, `out/convert.json`, `out/pick.json`, `out/robust.json`: final GA, conversion,
  scale-robust pick, robustness.
- `out/compare_old_new.json`: old vs new winner on both car models.
- `out/refit.json`, `out/refit_local.json`, `out/laptime_fit_ahead22.json`, `out/calibration.json`:
  the 22 mm refit.
- `out/v3_ahead41_*`: everything from the 41 mm model. `out/v2_scale110_*`: the earlier
  single-scale GA. `out/ga_v1_uncalibrated.json`: the first GA (superseded).
