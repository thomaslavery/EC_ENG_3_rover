# Simulator results: COTA track, `line_follower_split.ino`

All numbers come from the simulator in this folder (see [README.md](README.md)). Its absolute speed is
calibrated on **one** real number, the ~26 s round trip of the current sketch. Treat the predicted
times as estimates and the ranking as the useful part. Test on the car before trusting any of it.

## 1. Paste into `line_follower_split.ino`

The winner from the scale-robust GA (`out/pick.json`, finalist 2). `PENALTY_ATTACK = 1`,
`RET_HALF1_PENALTY_ATTACK = 1.0` and `PENALTY_RELEASE = 0.03` stay as they are, and so does the spin
(255 PWM / 280 counts, `BAR_PAUSE_MS` 50).

```cpp
//                       baseSpeed  penaltyCoef  kp     kd
const Tuning HALF1     = { 272,       0.50,        0.070, 0.37 };  // start bar -> middle
const Tuning HALF2     = { 300,       0.55,        0.079, 0.60 };  // middle -> end bar
const Tuning RET_HALF1 = { 298,       0.70,        0.077, 0.51 };

const unsigned long SPLIT_OUT_MS = 2280;
const unsigned long RET_SPLIT_EARLY_MS = 1660;   // positive: unsigned long is fine
const unsigned long BAR_ARM_OUT_MS = 8500;
const unsigned long BAR_ARM_RET_MS = 8600;
```

- **baseSpeed above 255 is intentional.** On straights the wheel commands clip at 255 (the sketch's
  `constrain`), so the car runs flat out. The penalty brings it below 255 in corners. The GA pushed
  HALF2 and RET_HALF1 to the top of the allowed range (300).
- **Where the switches land.** Outbound, HALF2 starts 2.28 s in, between T3 and T4. That is much
  earlier than now, so HALF2 (high kp/kd) handles the T4–T5 folds. On the way back, the sketch
  switches to RET_HALF1 at about 6.2 s (out leg 10.1 s − 2280 − 1660). That is on the long straight
  before T5, so RET_HALF1 takes the folds home.
- **BAR_ARM.** The sim's legs are 10.1 s out and 10.3 s back. The fastest runs reach the bars at
  9.7 s and 9.8 s (1st percentile). On a track at scale 1.00 those drop to 9.3 s and 9.6 s.
  8500 / 8600 ms arms in time for the bar at every scale from 1.00 to 1.20. Along the whole track
  there were 0 six-sensor "bar" readings away from the two real bars, so arming early costs
  nothing in the sim. Checked with exactly these constants (150 runs per scale): 98.7 / 100 / 100 %
  at scales 1.00 / 1.10 / 1.20. **The current 10000 / 12000 would miss the bar with these gains**
  (legs about 10 s). If the car ever stops or spins early at a corner, raise them.
- Using the sketch's `110 + x*50` style: 272 = 110 + 3.24*50, 300 = 110 + 3.8*50, 298 = 110 + 3.76*50.

### Predicted result

| | Round trip (timed after the 2 s start delay) | Success |
|---|---|---|
| Current sketch (working tree) | 26.5 s (real: ~26 s) | 99 % |
| Winner, track scale 1.00 / 1.10 / 1.20 | 19.95 / 20.84 / 21.93 s | 99.3 / 99.3 / 100 % |
| Winner, battery 8.4 V (NiMH) | 21.6 s | 100 % |

The predicted gain is about 5.7 s (−21 %). It comes from three things:
- higher speed between corners: lower penaltyCoef (0.5–0.7 instead of 1.8–2.1) together with
  higher kp/kd;
- HALF2 taking over before the folds;
- RET_HALF1 being just as fast.

See `out/speed_vs_s.png`: the winner is faster almost everywhere except the long straights,
where both sets are already at full speed.

### Alternatives (all ≥ 99 % at every scale; differences between them are within noise)

| # | HALF1 | HALF2 | RET_HALF1 | SPLIT_OUT_MS | RET_SPLIT_EARLY_MS | Time at 1.10 |
|---|---|---|---|---|---|---|
| 4 | 262, 0.50, 0.066, 0.35 | 300, 0.50, 0.080, 0.60 | 297, 0.70, 0.076, 0.59 | 2330 | 1350 | 20.86 s |
| 0 | 260, 0.50, 0.066, 0.30 | 300, 0.50, 0.080, 0.60 | 287, 0.70, 0.075, 0.53 | 2330 | 1450 | 20.88 s |
| 1 | 265, 0.50, 0.066, 0.35 | 293, 0.50, 0.079, 0.60 | 300, 0.75, 0.075, 0.53 | 2600 | 1420 | 20.87 s |
| 3 | 256, 0.50, 0.063, 0.28 | 300, 0.50, 0.080, 0.60 | 289, 0.70, 0.075, 0.55 | 2340 | 1190 | 20.90 s |

Same BAR_ARM (8500 / 8600) for all of them. All five are close variants of one solution. If the
winner fails on the car the same way every time (same corner), the alternatives will probably fail
there too. In that case step back toward the current sketch instead: raise penaltyCoef (e.g. 1.0)
and lower HALF2's baseSpeed.

### Caution: the GA sits on the edges of its search box

Several genes ended at the limits set in the prompt:
- penaltyCoef at 0.5 (minimum)
- kp ≈ 0.08 (maximum)
- HALF2 kd 0.6 (maximum)
- baseSpeed 300 (maximum)
- outbound switch at 0.9 m on the PDF (minimum)

That is the most aggressive corner of the box, which is also where model errors matter most: how
the tires and the sensor halo behave at the limit. This is the main reason to treat 20.8 s as
optimistic.

## 2. How much the time constants depend on the track scale

The gains only care about the shape of the track. The time constants depend on its absolute size.
Here are the winner's constants re-derived at each scale (`out/pick.json`):

| Scale | SPLIT_OUT_MS | RET_SPLIT_EARLY_MS | BAR_ARM out / ret | Out / return leg |
|---|---|---|---|---|
| 1.00 | 2210 | 1540 | 8500 / 8600 | 9.6 / 9.9 s |
| 1.10 (pasted above) | 2280–2300 | 1660–1680 | 8900 / 9000 | 10.1 / 10.3 s |
| 1.20 | 2400 | 1800 | 9400 / 9500 | 10.7 / 10.9 s |

- **The splits move about ±100 ms per ±10 % of scale.** That is only about ±40 mm along the track.
  So the 1.10 values kept 99–100 % success at 1.00 and 1.20 without re-deriving.
- **BAR_ARM is the one that matters.** It must stay below the leg time at the smallest plausible
  scale; hence 8500 / 8600.
- **Ranking across scales:** the winner ranks 3rd / 3rd / 1st of 5 at 1.00 / 1.10 / 1.20. All five
  finalists are within 0.1 s of each other at every scale, so the order among them is noise.
- **The first GA ran at scale 1.10 only** (`out/v2_scale110_*`). It found equally fast sets
  (20.7 s), but they dropped to 53–81 % success at scale 1.00. The final GA spreads every genome's
  runs over scales 1.00, 1.10 and 1.20, and that fixed it.

## 3. Calibration: what is measured, fitted and assumed

### Anchors from the car (user's memory)

1. Current sketch: ~26 s round trip, timed after the start delay; it completes reliably.
2. turn180_test: 255 PWM, cut at 290 counts from rest → exactly 180°. On the track, a 50 ms brake
   then 255 / 280 gives a 180 good enough to finish.
3. The line looked about one sensor pitch (9.5 mm) wide, with a thin grey edge.
4. Battery at full charge. Mass, geometry and PWM speeds were not measured.

### Fitted to those anchors

| Parameter | Value | Fitted to | Sim result |
|---|---|---|---|
| `track.scale` | 1.10 (track 2.01 m tall, 4.84 m start → turnaround) | Lap time together with `viscous_Nms` | Current sketch 26.6 s, 97 %, return leg 13.0 s > `BAR_ARM_RET` 12 s |
| `motor.viscous_Nms` | 2.4e-3 | Lap time | Top speed 0.82 m/s at PWM 255 on 9.0 V |
| `motor.rotor_inertia` / `brake_strength` | 4.0e-4 / 0.55 | The two 180s | 255/290 from rest: 182°; 50 ms brake + 255/280: 178° |
| `track.halo_mm` / `halo_dark` | 4 mm per side, 0.70 at the core edge | Lap time | Line darker than 50 % ≈ 9.8 mm wide (one pitch), faint fringe beyond |

**Lap time vs scale.** At scale 1.00 the current sketch's lap fits (26.0 s), but only 73 % of runs
finish. Scale 1.20 gives 27.7 s at 100 %. Lowering the battery instead of growing the scale
matched the time only at 3–45 % success. Grids: `out/laptime_fit_*.json`.

**What the spin fit says.** The sim's spin is nearly slip-free: about 6 % slip while spinning up
(135° at the cut against 144° from geometry), about 1 % by the end. A no-slip 180 needs 362 counts
per wheel, so the real car's wheels keep turning about 70 counts after PWM 0. That is coasting
against a soft brake, not tire slip. Less grip or more yaw inertia gave *less* rotation in the
model.

Rotor inertia alone (7e-4, ideal brake) also fits the spin, but it made the car too sluggish in the
T3–T5 hairpins: 45–80 % success. Two other pairs fit equally well: inertia 2.1e-4 with brake
0.10, and 3e-4 with 0.25 (`out/spin_fit.json`). The robustness check uses the first one: the
winner still gets 100 %, at 20.2 s.

**What the grey-edge fit says.** A 1–3 mm grey edge makes the sim car lose the line about 15 % of
the time even on straights; the current sketch then takes 37–42 s instead of ~26 s. A wider sensor
footprint did not fix it (`out/halo_fit.json`). So the sensors probably see more grey than the eye
remembers; toner absorbs infrared too.

**Line-width check.**
- With 4 mm / 0.7 at scale 1.10, the dark line is 9.8 mm wide, which matches "one sensor pitch".
- If the remembered 9.5 mm *included* the haze, the line alone would imply scale 0.3–0.4: a 0.6 m
  track. That contradicts the lap time and "about as tall as a person", so it is the weakest
  evidence.
- "As tall as a person" (~1.7 m) would be scale 0.93. At that scale the current sketch's return
  leg would be shorter than 12 s, and the real car could not work with `BAR_ARM_RET_MS` = 12000.

### Checks (`out/calibration.json`)

- **Spin at 170 PWM does not fit.** 170 / 450 gives 248° in the sim; the real car overturned only
  slightly. I did not fit to it (weaker data). It means slow spins are not modeled well; the GA
  never changes the spin.
- **History ranking.** Spearman(row, sim time) = −0.92: later rows are faster in the sim, as on the
  car. The sim does not agree that the reverted stash was worse: it predicts 28.3 s against 29.4 s
  for row 9. Row 4 (170 PWM spin) fails in the sim because of the overturn above.
- **Folds T3–T5.** The car slows to 0.11 m/s, pivots 46 % of the time, and has no line 21 % of the
  time, as seen on the car.
- **False bars.** None anywhere except the two real bars.
- **Robustness of the winner** (`out/robust.json`):

  | Change | Winner | Success |
  |---|---|---|
  | Mass 0.39 kg | 20.95 s | 99 % |
  | Battery 8.4 V | 21.6 s | 100 % |
  | Grey edge 3 mm | 21.4 s | 100 % |
  | Grey edge 6 mm | 20.5 s | 100 % |
  | Other spin fit | 20.2 s | 100 % |

### Assumed, not measured

- Battery fixed at 9.0 V open circuit (6 fresh alkaline AA), sagging under load.
- Mass 0.43 kg (parts estimate without bumpers: 0.385 ± 0.05 kg).
- Wheel track 141 mm, wheel diameter 70 mm, sensor pitch 9.525 mm. The pitch is from the datasheet:
  [Pololu QTRX for Romi/TI-RSLK](https://www.pololu.com/product/3672),
  [Romi chassis](https://www.pololu.com/product/3500).
- **Sensor array 41 mm ahead of the axle.** This is fitted, and the result depends on it heavily.
  Pololu puts the array just in front of the battery box ([Romi guide](https://www.pololu.com/docs/0J68/6)).
- Tire grip μ 1.12 and slip stiffness (fitted on hairpin behaviour), CG 21 mm behind the axle, yaw
  inertia 1.5e-3 kg m².
- Read timing from the ECE3 library: each `ECE3_read_IR` takes ~4.0 ms, not the 2.6 ms in the
  sketch comment, because the dimmable emitters add 300 µs on and 1200 µs off. So the PD runs about
  every 8 ms.

## 4. Measurements that would tighten this most

1. **The outbound leg time the sketch prints over Serial** ("outbound leg took … ms") for one run
   of the current sketch. This pins scale × speed directly.
2. **turn180_test's "at cut" and "stopped" counts.** The sim predicts 290 → about 370. A much lower
   stopped count would mean tire slip rather than coasting, which changes the brake and inertia fit.
3. **Distance from the IR array to the wheel axle.** The hairpin behaviour depends on it most.
4. **One printed length** (e.g. the long straight, or the number of sheets). This replaces the
   fitted scale.
5. **The car's mass.**

## 5. Files

- `out/path_winner.png`, `out/path_current.png`: path colored by LED section.
- `out/speed_vs_s.png`, `out/error_vs_time.png`, `out/ga_convergence.png`: speed along the track,
  line error over time, and GA progress.
- `out/ga.json`, `out/convert.json`, `out/pick.json`, `out/robust.json`: final GA, conversion,
  scale-robust pick, robustness.
- `out/calibration.json`, `out/laptime_fit_*.json`, `out/halo_fit.json`, `out/spin_fit.json`:
  calibration and fits.
- `out/v2_scale110_*`: the earlier single-scale GA. `out/ga_v1_uncalibrated.json`: the first GA,
  before any of the user's data (superseded).
