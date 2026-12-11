# TI-RSLK line-follower simulator + GA (COTA track)

Python simulator of `line_follower_split/line_follower_split.ino` on the COTA track, plus a
genetic algorithm that tunes the three PD sections. Use it to pick a few parameter sets to
try on the car. It does not replace testing on the car. Results are in [RESULTS.md](RESULTS.md).

## Setup

```powershell
python -m pip install --user numpy scipy matplotlib numba pymupdf
```

Run everything from the repo root (`EC_ENG_3_rover`). The first run of each command compiles
the numba core (~20 s) and blurs the track map into `sim/track/cache/` (~5 s).

## Interactive visualizer

```powershell
python -m sim.viz
```

Then open http://localhost:8765 (`--port` to change it). It takes about 10 s to start.

- **Sidebar sliders** cover every tuning constant. A changed value turns its label yellow.
- **Presets:** current sketch, `current-best` tag, sim winner, and the RESULTS.md alternatives.
- **Model:** track scale, battery voltage, random seed, and Monte Carlo variance on/off.
- **Play** runs one simulation, then animates the car (to scale, with the sensor array) along a
  trail colored by LED section. The HUD shows time, section, speed, line error, PWM and penalty.
  At the end it shows the round trip, or the failure reason and where it happened (red X).
- **Pause / scrub:** use the slider. Clicking a plot jumps there.
- **View:** mouse wheel zooms, drag pans, double-click fits the whole track. "Follow car" keeps
  the car centered.
- **Run N** runs a Monte Carlo batch: success %, mean ± sd, p90, and failure kinds.
- **Copy as C++** prints the slider values in the sketch's format.

It calls the same `Sim.run` as the CLI tools, so the same values and seed give the same times.
The track picture is the sensor's-eye map: the modeled grey edge, blurred by the sensor footprint.
Only the standard library is added (`http.server`); there are no new packages.

## Commands

| What | Command | Time (16 cores) |
|---|---|---|
| Rebuild the track model from the PDF | `python -m sim.trackgen` | 15 s |
| Calibration + validation report | `python -m sim.calibrate` (`--search` re-runs the parameter search) | 3 min |
| Genetic algorithm (scale-robust: runs spread over 3 track scales) | `python -m sim.ga --scales 1.0 1.1 1.2` (`--pop 96 --gens 100 --runs 21 --final 201`) | 12 min |
| Times back + BAR_ARM + time-based re-check | `python -m sim.convert` | 3 min |
| Scale-robust final pick (scales 1.00 / 1.10 / 1.20) | `python -m sim.pick` | 6 min |
| Scale / mass / battery robustness of the converted sets | `python -m sim.robust` | 3 min |
| Dynamics refit for the measured 22 mm array (pass 1, then pass 2 around config.toml) | `python -m sim.refit` then `python -m sim.refit --local --tw 0.05 --out refit_local.json` | 10 + 10 min |
| Lap-time fit (track scale x gearbox loss vs the real 26 s) | `python -m sim.laptime_fit --scales 1.0 1.1 1.2 --visc 2.4e-3 3e-3` | 2 min |
| Plots | `python -m sim.plots` | 20 s |

One simulation from Python:

```python
from sim import model as M, core as C
sim = M.Sim()                      # config.toml, full Monte Carlo variance (M.Sim(var=0) = nominal car)
fw = M.parse_ino()                 # constants read from the sketch as it is on disk
fw["HALF2"] = (255, 1.8, 0.04, 0.35)   # change anything
r, log = sim.run(fw, seed=1, log=True)
print(C.STATUS_NAMES[int(r[C.R_STATUS])], r[C.R_TOTAL], r[C.R_OUTLEG], r[C.R_RETLEG])
print(M.summarize(sim.run_many(fw, range(100))))   # success rate, mean, std, p90, failure kinds
```

## Files

| File | Contents |
|---|---|
| `config.toml` | Every car, track, timing and variance parameter, each tagged measured / datasheet / assumed / fitted |
| `trackgen.py` | Renders the PDF at 20 px/mm (kept at 4 px/mm), traces the centerline (4.40 m START→TURNAROUND), locates both bars |
| `core.py` | Numba core: chassis + tire + motor + battery dynamics at 4 kHz, IR array, and the firmware port |
| `model.py` | Config → arrays, sketch parser, tuning history (prompt section 7), `Sim` wrapper |
| `calibrate.py` | Spin and straight-line predictions, history ranking (Spearman), scale ±10 %, false-bar check |
| `ga.py` | GA with position-based section switching and position-armed bar detection |
| `convert.py` | Position splits → `SPLIT_OUT_MS` / `RET_SPLIT_EARLY_MS` / BAR_ARM, re-checked with time switching |
| `pick.py` | Runs each converted finalist at scales 1.00 / 1.10 / 1.20 and picks the one that stays >= 95 % everywhere |
| `robust.py` | Re-checks the current sketch and the top converted sets for mass 0.39 kg, 8.4 V battery, array 19 / 25 mm, grey edge 3 / 6 mm, the pass-1 refit car |
| `refit.py` | Random search for the car dynamics with the array fixed at the measured 22 mm (scores: sketch + history complete, real 180s, 26 s) |
| `laptime_fit.py` | Grid used to fit `track.scale` and `motor.viscous_Nms` to the real 26 s round trip |
| `viz.py`, `viz.html` | Interactive visualizer (local web page, port 8765) |
| `plots.py` | `out/path_*.png`, `out/speed_vs_s.png`, `out/error_vs_time.png`, `out/ga_convergence.png` |
| `track/` | `COTA_TRACK.pdf` (copy), `track_base.npz` (render + centerline), `cache/` (blurred maps) |
| `out/` | JSON results and plots |

## What is modelled

- **Firmware**, ported from the sketch: `readLine` (integer normalisation, lost line → ±3500
  toward `lastValidError`), bar detector (per-sensor `barSeenMs`, 12 ms window, `CROSSBAR_SAMPLES`),
  `BAR_ARM`, `onHalf2`, PD with the EMA-filtered derivative, penalty attack/release,
  `MIN_BASE_SPEED` clamp, `(int)` truncation, `constrain(±255)`, and
  `startTurn` / `turningStep` / `finishTurn`. Blocking `delay()`s are included. So are
  `AUTO_SPLIT_RET` with `unsigned long` wrap of `RET_SPLIT_EARLY_MS` and `START_DELAY_MS`.
- **Timing, from the library source.** `ECE3_read_IR` takes about 4.0 ms, not 2.6 ms. The
  emitters are dimmable, so each read has a 300 µs wait on, the full 2500 µs RC loop (it
  never exits early), and a 1200 µs wait off. So the 5 ms PD update actually runs about
  every 8 ms (every second read). The 8 lines discharge in parallel, so there is no
  per-sensor time skew. There is per-read jitter and crystal error.
- **IR array.** 8 sensors at 9.525 mm pitch. Each has a Gaussian footprint over the rendered
  track, which keeps the grey halo. The RC model is `raw = a_i / (R + ambient)`, with `a_i`
  and the black reflectance per sensor set so that white → `minVal` and black → `maxVal`.
  It adds noise and polling quantisation, and clips at 2500.
- **Drivetrain.** DRV8838 averaged PWM. PWM 0 brakes (slow decay, strength fitted to the real 180s). DC motor: R, ke, gear
  efficiency, Coulomb + viscous friction, reflected rotor inertia. 6-cell battery with
  internal resistance and sag. Encoders count 360 per wheel revolution, signed.
- **Chassis.** Planar rigid body with brush-like combined-slip tires, so the car can skid. It
  has rolling resistance, a rear ball caster, and longitudinal and lateral load transfer.
- **Monte Carlo.** L/R motor gain, wheel diameters, tire and caster friction,
  rotor inertia, sensor noise, loop jitter, clock error, start pose, black reflectance (run
  and per sheet), and Poster-Mode sheet misalignment. All of these are in `config.toml`.
  The battery is fixed at full charge (9.0 V open circuit, sags with load).
- **Failures detected** (simulator truth, not firmware):
  - lost line for good
  - off track
  - jumped to another strand
  - false bar (early spin or stop)
  - missed bar
  - reversed direction
  - timeout
