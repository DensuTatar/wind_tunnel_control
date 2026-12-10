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

## Sensor timeout and saved baseline

If a MEASURE reply does not arrive within `SENSOR_REPLY_TIMEOUT_S` (0.5 s, `measurement_settings.py`), the serial link is resynchronised with a PING (late replies are discarded), the session and homing are kept, and the scan **skips that node**: its row in the scan CSV has empty values, `n_readings = 0` and `status = SENSOR_FAILED` (all other rows have `status = OK`). The scan carries on with the next node, the UI logs the skipped node and the finish message shows how many were skipped. Only a link that no longer answers the PING stops the scan. Firmware errors (for example `ERR,AIR_SPEED_...`) are not skipped. A timeout during the baseline stops the baseline (the session stays usable; run it again).

Every baseline also writes a small `baseline_*.json` (sigma, T_int, rate, mean, recommended N) next to its raw CSV, and every scan that used a baseline writes `scan_*_baseline.json` next to its CSV with the values behind its `n_eff` and `se_ms` columns.
