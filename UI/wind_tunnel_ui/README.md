# Wind tunnel control UI — custom ESP32

See the [repository README](../../README.md) for commissioning, protocol, hardware safety and testing. Run `python -m pip install -r requirements.txt`, then `python main.py` from this folder. Simulation requires no ESP32. The two custom modes share a single USB serial connection. Do not upload custom firmware to your working FluidNC board unless you intend to replace FluidNC.

Data in `measurements/simulation/` and `measurements/demo/` is not experimental data. `measurements/real/` is reserved for implemented, validated physical sensor readings. FS7 acquisition and the supplied calibration are implemented; validate against hardware before experiments.

## Coarse sweep (measurement strategy, step 1)

In the UI the coarse sweep box shows a one-line summary of what will run (points, X/Z range, settle time, N) and a closed dropdown **Advanced coarse sweep settings**. A new user can press START AUTOMATIC SCAN with the defaults; the dropdown holds X/Z start and end, points, settle time, readings per point (N), *Use recommendation* and *Reset to 5*. The values stay active while it is closed. The dropdown is the reusable `CollapsibleSection` in `gui.py`.

The scan tab opens with the 14 × 13 coarse grid (`measurement_settings.py`: pitch 24.6 mm in X, 23.8 mm in Z, centred in the travel, so the margins are 12.1 mm and 12.2 mm). `backend/measurement/grid.py` builds it, `backend/measurement/sampling.py` takes the readings at each node (`sample_node`: n raw readings, mean, scatter, timestamps). A scan writes `measurements/<source>/scan_*.csv` (one row per node: i, j, x, z, mean, std, n, span, time) and `measurements/<source>/raw/scan_*_raw.csv` (every reading with its time).

## Baseline (sigma and T_int)

After homing, the **Automatic scan** tab has a *Baseline* box. START BASELINE records the sensor for the chosen
duration (default 60 s) with the probe standing still, then computes sigma (after removing a linear trend) and T_int
(autocorrelation integral to the first zero crossing). Raw readings are saved in `measurements/<source>/baseline/`.
The result also shows the averaging time and number of readings needed for SE = 0.1 m/s; this recommendation is
advisory only. `Readings / point (N)` defaults to 5 and is the exact number of raw sensor readings acquired at each node, independent of the recommended duration. Use recommendation (inside the *Advanced coarse sweep settings* dropdown) copies the raw reading recommendation into the spinbox (if within its 1–10,000 range); Reset to 5 restores the default. Recommendations above the limit are shown but cannot be applied automatically. Selecting fewer readings may fail the target SE. The scan still saves timestamps, estimated effective sample count, estimated SE and `se_target_met` when a baseline is available. The recommendation assumes baseline sampling rate and flow statistics remain representative. Cancel baseline stops it without losing the homed state.
Drift rate is not part of the baseline yet. Code: `backend/measurement/baseline.py`, `WindTunnelController.run_baseline`.

## Raw voltage and conversion to m/s

The ESP32 sends the raw FS7 output voltage U (volts, after the ÷3 divider is undone); the PC converts it to m/s (`backend/measurement/fs7.py`, constants in `measurement_settings.py`) with the formula U = U0·√(1 + k·vⁿ). Speeds at or below U0 are reported as 0 m/s, so the voltage is the only place where sub-U0 noise stays visible.

Every CSV has the voltage as its **last column, `voltage_v`**: the baseline CSV (`k, t_s, speed_ms, voltage_v`), the raw sweep CSV (`i, j, k, t_s, speed_ms, voltage_v`: each reading) and the node CSV (the last column after `status`: the mean voltage of the node's readings; empty for a `SENSOR_FAILED` node). The simulator writes the voltage that belongs to its speed. Refinement files will get the same column.

## Refinement round 1

Button **START REFINEMENT (ROUND 1)** (scan tab, own dropdown *Advanced refinement settings*). It refines the last finished coarse sweep, or a scan CSV chosen with *Load scan CSV…* in the dropdown. It needs a baseline in this session ("Run a baseline first" otherwise) and a sweep that was recorded with a baseline. The sweep's N, settle time and feed are reused and cannot be changed for the refinement, so both datasets are consistent. The probe is homed once at the start, and stays where it ends. There is no time limit (T_max).

1. **Corner test** on all 6 pairs of the 4 corners of each cell: a pair counts if |ΔU| > k·√(SE₁²+SE₂²) and |ΔU| > ΔU_tol. A cell is flagged if one pair counts or a corner failed (SENSOR_FAILED).
2. **Spot checks:** max(1, round(3 % × unflagged cells)) unflagged cells, drawn with a seeded random generator (fresh seed every press unless *Fixed seed* is set; the seed is saved in the decisions file and report).
3. **Centres** of flagged and spot-check cells are visited along a nearest-neighbour path that is fixed before the leg starts.
4. **Centre test:** Û = mean of the 4 corners, r = U_centre − Û, SE_res = √(SE_c² + Σ(¼·SE_j)²). The cell is refined if |r| > k·SE_res and |r| > ΔU_int. A cell with a failed corner cannot be tested and is refined; a failed centre is reported and not refined; a cell is not refined if its halved width or height is below d_min.
5. **Edge midpoints** of the refined cells (shared midpoints once) are visited along a second nearest-neighbour path planned after the centre test.

All SE values are those of the nodes themselves (baseline σ and T_int, N and span of the node). Defaults: k = 2, ΔU_tol = 0.3 m/s, ΔU_int = 0.3 m/s, spot checks 3 %, n_miss_max = 1, d_min = 6 mm (all in `measurement_settings.py`). A warning is logged if ΔU_tol or ΔU_int is below what the typical node SE can resolve. More spot-check misses than n_miss_max means the coarse grid is too coarse for this flow (reported, not an error). Failed nodes are skipped, flagged `SENSOR_FAILED` and listed in the report.

Files, in the same `measurements/<source>/` folder (the coarse sweep CSV is never changed):

| File | Content |
|---|---|
| `refinement_*.csv` | the new nodes: `timestamp, stage, cell, i, j, x_mm, z_mm, speed_ms, …, status, voltage_v`; `stage` = `centre`, `spot_centre`, `midpoint`; `i`, `j` in units of the coarse spacing (3.5 = halfway) |
| `refinement_*_decisions.csv` | one row per cell: flags, spot check, centre values, prediction, r, SE_res, thresholds, decision, refined, blocked by d_min, miss, seed |
| `refinement_*_combined.csv` | ALL data: the coarse rows exactly as recorded (`stage` = `coarse`) plus the new rows; `voltage_v` last. Compare rows by `timestamp`; `t_s` counts from the start of each run |
| `refinement_*_report.json` | parameters, seed, counts, spot-check misses, `grid_too_coarse`, failed nodes, warnings, file paths |
| `refinement_*_baseline.json` | copy of the baseline summary used |
| `raw/refinement_*_raw.csv` | every reading of the new nodes (`stage, i, j, k, t_s, speed_ms, voltage_v`) |

A stop (SOFTWARE HOLD) still writes these files with what was measured, and `completed` is false in the report. Drift correction, reference nodes, σ update and a second round are not implemented.

## Sensor timeout and saved baseline

If a MEASURE reply does not arrive within `SENSOR_REPLY_TIMEOUT_S` (0.5 s, `measurement_settings.py`), the serial link is resynchronised with a PING (late replies are discarded), the session and homing are kept, and the scan **skips that node**: its row in the scan CSV has empty values, `n_readings = 0` and `status = SENSOR_FAILED` (all other rows have `status = OK`). The scan carries on with the next node, the UI logs the skipped node and the finish message shows how many were skipped. Only a link that no longer answers the PING stops the scan. Firmware errors (for example `ERR,AIR_SPEED_...`) are not skipped. A timeout during the baseline stops the baseline (the session stays usable; run it again).

Every baseline also writes a small `baseline_*.json` (sigma, T_int, rate, mean, recommended N) next to its raw CSV, and every scan that used a baseline writes `scan_*_baseline.json` next to its CSV with the values behind its `n_eff` and `se_ms` columns.

## Live results

The Live results tab (vertically scrollable when the window is small) shows the air velocity and the raw sensor voltage U (in volts, the value the ESP32 sends before the PC converts it to m/s) for the latest reading, a velocity plot with a raw-voltage plot below it (last 250 readings each), and a table with time, X, Z, speed and voltage per reading.

### Probe map

Below the two plots, the Live results tab shows a map of the probe in X and Z (mm), with home (0, 0) at the origin. Before a run it shows the grid set in the advanced coarse sweep settings (it follows the number of points and the start/end values). During a run:
- grey hollow markers are nodes still to be visited; each visited node fills with colour; a red cross marks a node whose sensor failed (`SENSOR_FAILED`);
- a line joins the visited nodes in visiting order (straight lines, homing not drawn; positional accuracy is assumed);
- a larger white ring marks the probe's current position (hidden when the position is unknown);
- in a refinement round the coarse grid stays visible as small dim dots, the centre path (diamonds) is drawn as soon as it is planned, and the midpoint path (squares) appears once the centre test has decided which cells are refined.
The view is fixed to the machine travel (0–344 mm in X, 0–310 mm in Z, plus a small margin) and cannot be zoomed, panned or auto-scaled; the plot height follows its width so the whole area is always visible at equal X and Z scale (maximum width 800 px), centred in the tab. It is kept after a run until the next run starts or the grid settings change.

### Live display during a baseline

While a baseline records, every reading is streamed to the Live results tab: the velocity and raw voltage boxes show the latest reading and both plots show the last 1500 readings (about 9 s at ~170 readings/s). The plots are cleared when a baseline starts and are redrawn at most 10 times per second. The table gets no rows during a baseline (it would fill with ~10,000 rows); the full recording is still saved to the baseline CSV when the run finishes.

### Link diagnosis (missing MEASURE reply)

If a MEASURE reply does not arrive within 0.5 s, the link is resynchronised and the event log shows a `LINK:` line with the cause, and the same line is appended to `measurements/<source>/link_diagnostics.log` (so several runs can be compared). The short cause is one of:
- **nothing received**: no byte came back although PING works (reply or command lost, or a USB stall);
- **late reply**: the reply arrived after the 0.5 s limit (a delay, not a loss);
- **corrupted data**: bytes arrived but not a valid reply (cable or interference); the damaged lines are shown;
- **ESP32 reset**: a boot message was seen (the reset reason, for example `BROWNOUT_RST`, is shown); the ESP32 is no longer homed, so re-home;
- **PING also unanswered**: the link is dead; the session must be reconnected.
The detail also gives the bytes received, the time since the last good reply and how fast PING was answered. A baseline that fails still stops (nothing is saved), but the message says after how many readings.
