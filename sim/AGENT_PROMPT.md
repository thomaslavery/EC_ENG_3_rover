# Task: build a high-fidelity simulator of our line-following car on the COTA track, then use a genetic algorithm to find the best tuning per track section

You are working in the repo `D:\D_coding\UCLA\ECE 3\EC_ENG_3_rover`. It holds Arduino (Energia) sketches for a **TI-RSLK MAX** robot (MSP-EXP432P401R LaunchPad) used in UCLA ECE 3. The car follows a printed black line, spins 180° at the end bar, drives back, and stops at the start bar. Goal: the fastest reliable round trip.

Build everything in a new folder `sim/` (Python 3, numpy/scipy/matplotlib; numba or multiprocessing for speed is fine). Do **not** edit the existing sketches, and do **not** try to compile them: the user compiles and uploads in the Arduino IDE themselves.

---

## 1. Sources of truth (read these first, fully)

| What | Where |
|---|---|
| Firmware to simulate | `line_follower_split/line_follower_split.ino` (current working-tree version, including uncommitted changes) |
| 180-turn test sketch | `turn180_test/turn180_test.ino` |
| ECE3 library (IR read + encoders) | `C:\Users\overk\Documents\Arduino\libraries\ECE3_Library` |
| Track | `C:\Users\overk\Downloads\COTA_TRACK.pdf` (copy it into `sim/track/`) |
| Tuning history | git log of `line_follower_split/`, the tag `current-best`, `stash@{0}`, and section 7 below |

The firmware is the spec. Port its logic **line for line** into the sim (readLine, bar detection, onHalf2, PD + derivative filter, penalty attack/release, MIN_BASE_SPEED clamp, constrain(±255), startTurn / turningStep / finishTurn, AUTO_SPLIT_RET, START_DELAY, BAR_ARM times, lastValidError behaviour when the line is lost, `unsigned long` wrap-around of `RET_SPLIT_EARLY_MS`). Keep the same timing structure: sensors are read on every pass of `loop()` (~2.6 ms per `ECE3_read_IR`, measure/derive from the library if possible), the PD update runs every `LOOP_PERIOD_US` = 5 ms, and `delay()` calls block. If my summary here disagrees with the code, the code wins.

---

## 2. Simulate everything, as high fidelity as you can

### Track
- Rasterize the PDF at high resolution (≥ 20 px/mm at printed scale). Keep the **grey gradient halo** around the black line: the sensors see it.
- Extract the centerline as an arc-length–parameterized curve `s ∈ [0, L]` from START HERE through T1…T16 to the TURNAROUND bar. Also locate both bars.
- Printed scale is **unknown** (the PDF is printed in Adobe "Poster Mode" and taped together). Make it a config value `track_scale` and ask the user for one real measurement, e.g. the overall printed length or the length of one straight. Until then, use a placeholder, flag every result as scale-dependent, and run a sensitivity check at ±10%.
- Optionally model tape seams and sheet misalignment (small lateral offsets / reflectance stripes at tile boundaries).

### IR sensor array
- 8 reflectance sensors (sensor 0 = rightmost, weights +3500 … −3500). Find the **sensor pitch, the array's distance ahead of the wheel axle, and height above the floor** (RSLK MAX docs / Pololu QTRX datasheet; mark as "verify by measuring").
- Each sensor sees a footprint (Gaussian-weighted disk, a few mm), not a point. Reflectance from the raster → raw RC-discharge time (0–2500 µs, saturating at 2500 like the library timeout). Fit this mapping so white and black reproduce the fixed calibration in the sketch: `minVal = {978, 680, 794, 657, 702, 711, 862, 885}`, `maxVal = {2500, 2500, 2488, 2139, 2046, 2500, 2500, 2500}`. Then normalize exactly like `readLine()` does.
- Add read noise and the time skew between sensors within one read if the library reads them sequentially.

### Drivetrain
- DRV8838 drivers: DIR + PWM, PWM 0–255. With `nSLEEP` high and PWM = 0 the driver **brakes** (shorts the motor), it doesn't coast. Model that.
- DC gearmotor model per wheel: armature resistance, back-EMF constant, gear ratio, gearbox friction (Coulomb + viscous), dead zone at low PWM, left/right mismatch. Battery: 6 × AA with internal resistance and voltage sag under load. Battery voltage should be a per-run random variable (fresh vs. drained).
- Encoders: counts per wheel revolution from the ECE3 library / RSLK docs. Reproduce what `getEncoderCount_*` returns (does it count direction or only pulses?).

### Chassis dynamics (not just kinematics)
- Planar rigid body: mass, yaw inertia, wheel radius (~35 mm nominal), track width (~140 mm nominal), CG position, rear caster ball drag.
- Tires: longitudinal and lateral slip with a friction model (brush or simplified Pacejka) so the car **can skid** in hairpins, during hard launch, during the 255-PWM spin, and during braking. Rolling resistance.
- Integrate at ≥ 1 kHz (smaller if stiff), with the controller running on its own 2.6 ms / 5 ms schedule plus random loop jitter.

### Variance (Monte Carlo)
Every evaluation should average over randomized runs. Randomize at least: battery voltage, left/right motor gain mismatch, tire friction, sensor noise, loop timing jitter, small start-pose error (position and heading at the start bar), and track print reflectance. Expose all distributions in one config file.

---

## 3. Calibrate and validate before optimizing

1. **Ask the user for measurements** (give them this list; use clearly-flagged nominal values until they arrive):
   1. Printed track size (one real length).
   2. Time to drive 1 m straight at PWM 100, 175, 255.
   3. Launch: time from standstill to full speed at 255 (slow-mo phone video is fine).
   4. Wheel track width, wheel diameter, and how far the sensor array sits ahead of the axle.
   5. Mass of the car with batteries.
   6. Any real round-trip times they have, with the parameters used.
2. **Fit the spin** to the known turn data: at PWM 255, cutting the motors at ~280–290 average encoder counts gives ≈ 180° (start of turn from rest after a 50 ms stop at the bar). At PWM 170, ~410–450 counts gives ≈ 180°, with 450 slightly overturning. Use `turn180_test.ino` as the scenario.
3. **Validate behaviour qualitatively**: with the current parameters the car must complete the full round trip; it must slow down and pivot in the T3–T5 "ribbon" folds; check whether the 6-sensor bar detector false-triggers anywhere after the BAR_ARM times.
4. **Validate ranking** against the tuning history in section 7. The user believes later parameter sets were faster, with run-to-run variance. Report how well the sim's ranking agrees (e.g. Spearman correlation), and that `stash@{0}` was reverted (treat it as "probably worse").
5. Report a calibration summary with an honest accuracy estimate before moving on.

---

## 4. Optimization: per-section parameters with a genetic algorithm

### Fix these
- `PENALTY_ATTACK = 1`, `RET_HALF1_PENALTY_ATTACK = 1`, `PENALTY_RELEASE = 0.03`.
- Keep all bar-detection, turn and other constants as in the firmware unless a check in section 3 shows they cause failures.

### "Forget the times"
The firmware switches sections by **time** (`SPLIT_OUT_MS`, the auto return split, `RET_SPLIT_EARLY_MS`). Time-based switching couples the tuning to the speed, which makes optimization messy. So during the GA, **switch sections by position on the track** instead:
- Outbound: `HALF1` from the start bar to boundary `s_out`, then `HALF2` to the turnaround bar.
- Return: `HALF2` from the turnaround bar back to boundary `s_ret`, then `RET_HALF1` to the start bar.
- `s_out` and `s_ret` are genes too (bounded to sensible regions; let the GA discover where the split belongs, e.g. around T5/T6).

### Genome
Per section (`HALF1`, `HALF2`, `RET_HALF1`): `baseSpeed` (100–300; values above 255 are legal in the firmware, wheel commands get clipped), `penaltyCoef` (0.5–3.5), `kp` (0.015–0.08), `kd` (0–0.6). Plus `s_out`, `s_ret`. Write `baseSpeed` as plain numbers in the output (the current `X + c * 50` form in the sketch is misleading).

### Fitness
- Evaluate each individual over N Monte Carlo runs (start ~20, raise for finalists).
- Primary: robust round-trip time, e.g. mean + 1·std, or the 90th percentile.
- Heavy penalty for any failure: losing the line for good, leaving the track, a false bar (early spin or stop), missing a bar, or timing out. Target ≥ 95 % success; report the success rate for every finalist.

### GA settings (starting point, tune if needed)
- Population 80–120, tournament selection, elitism (top 2–5), blend/SBX crossover, Gaussian mutation scaled to each gene's range with decay, 100+ generations or until stalled.
- **Seed** the initial population with the tuning history (section 7), especially the current working-tree values and `current-best`.
- Parallelize across cores. Fixed RNG seeds so runs are reproducible; re-evaluate the final top 10 on **fresh** seeds with N ≥ 200 to avoid picking a lucky individual.

---

## 5. "Put the times back"

The firmware still needs time-based splits, so convert the winning position-based solution:
1. Run the best individual many times. Record when the car crosses `s_out` on the way out → `SPLIT_OUT_MS` (use the median; report the spread).
2. The firmware computes the return split as `splitRetMs = outLegMs − SPLIT_OUT_MS − RET_SPLIT_EARLY_MS`. From the runs, find the `RET_SPLIT_EARLY_MS` that makes the time-based switch land closest to `s_ret`. Note it may be negative; tell the user to change its type to `long` if so.
3. Check `BAR_ARM_OUT_MS` / `BAR_ARM_RET_MS` still fall after every false-bar risk and before the real bars, given the new speeds. Propose new values if not.
4. **Re-simulate with the firmware's real time-based switching** under the full variance model and compare with the position-based result. If it gets noticeably worse, do a small local search over `SPLIT_OUT_MS` and `RET_SPLIT_EARLY_MS` with the section gains held fixed.

---

## 6. Deliverables

- `sim/` Python package with a README: how to run one simulation, the calibration, and the GA. One config file for all car/track/variance parameters, with each nominal value marked "measured" or "assumed".
- Plots: the car's path over the track colored by section (same colors as the car's RGB LED: outbound HALF1 blue, outbound HALF2 red, spin white, return HALF2 yellow, return RET_HALF1 cyan), speed vs. arc length, error vs. time, GA convergence.
- `sim/RESULTS.md`: calibration accuracy, validation against history, the winning parameters as **ready-to-paste constants** for `line_follower_split.ino` (`HALF1`, `HALF2`, `RET_HALF1`, `SPLIT_OUT_MS`, `RET_SPLIT_EARLY_MS`, any BAR_ARM changes), predicted round-trip time and success rate vs. the current parameters, and the top 3–5 alternatives to try on the real car.
- Be honest about uncertainty: say which results depend on assumed (unmeasured) values. Treat the sim as a filter for which few sets to test on the real car, not a final answer.

---

## 7. Tuning history (oldest → newest; assume newer was faster, with variance)

`{baseSpeed, penaltyCoef, kp, kd}`. Base shown evaluated (e.g. `80 + 1.8 * 50` = 170). "—" = not recorded.

| # | Source | HALF1 | HALF2 | RET_HALF1 | SPLIT_OUT_MS | RET_SPLIT_EARLY_MS | ATTACK |
|---|---|---|---|---|---|---|---|
| 1 | commit `ab15047` | 135, 1.8, 0.04, 0.15 | 220, 1.6, 0.04, 0.3 | (none, used HALF1) | 5800 | 500 | 0.7 |
| 2 | commit `df3ac14` | 170, 1.8, 0.032, 0.15 | 220, 1.6, 0.04, 0.3 | 150, 1.8, 0.05, 0.15 | 5800 | 200 | 0.7 |
| 3 | working copy | 170, 1.8, 0.032, 0.15 | 220, 1.6, 0.04, 0.3 | 160, 1.8, 0.055, 0.15 | 5600 | 100 | — |
| 4 | working copy | 170, 1.8, 0.032, 0.15 | 220, 1.6, 0.04, 0.35 | 160, 1.8, 0.055, 0.15 | — | — | — |
| 5 | working copy | — | 255, 2.3, 0.04, 0.35 | — | — | — | — |
| 6 | working copy | — | 265, 2.5, 0.04, 0.35 | 235, 2.5, 0.055, 0.15 | — | −100 | — |
| 7 | commit `c56e35a` "works on 3" | 220, 2.3, 0.032, 0.15 | 235, 2.5, 0.04, 0.35 | 235, 2.5, 0.05, 0.15 | 5000 | −200 | 0.9 |
| 8 | `stash@{0}` (**reverted**) | 210, 1.5, 0.032, 0.15 | 235, 1.8, 0.035, 0.27 | 235, 2.3, 0.05, 0.15 | 5000 | −200 | 1 |
| 9 | commit `ce6cf92`, tag `current-best` | 220, 2.3, 0.032, 0.15 | 235, 2.1, 0.04, 0.35 | 235, 2.5, 0.05, 0.15 | 5000 | 0 | 0.9 |
| 10 | working copy | 220, 2.1, 0.034, 0.15 | 245, 2.1, 0.04, 0.35 | 235, 2.5, 0.05, 0.15 | 5000 | — | 0.9 |
| 11 | **current working tree** | 220, 2.1, 0.034, 0.15 | 275, 1.8, 0.04, 0.35 | 235, 2.1, 0.05, 0.15 | 5000 | 100 | 1 |

`PENALTY_RELEASE` was 0.03 throughout. The 180 turn changed over time: rows 1–3 used a line-seeking spin (min 300 / max 450 counts, PWM 120–150); from row 4 it is a fixed encoder spin, first PWM 170 with 410–450 counts, from row 5 PWM 255 with 290 then 280 counts, with a 50 ms stop at the bar before the spin (`BAR_PAUSE_MS`). `CROSSBAR_SAMPLES` went 2 → 1 at row 7.

Observations from the history to check in the sim: gains came mostly from carrying more speed through curves (speed at |P term| = 50 rose for every section) rather than higher straight-line speed; lowering the penalty only stuck when kp/kd were kept high (row 8 softened all three and was reverted); HALF2 base 275 > 255 clips wheel commands on straights, which may reduce steering authority on the long straights (T14–T15, T16).

---

## Track notes (from the PDF)

START HERE bar → T1 → T2 (long sweeping right) → T3/T4/T5 "ribbon" folds (tight hairpins close together; the sensor array may see two strands at once) → long straight up to T6 hairpin → T7, T8 → T9/T10 wiggles → T11, T12, T13 → T14 → straight → T15 hairpin → T16 long diagonal straight → TURNAROUND bar. The return runs the same path backwards.
