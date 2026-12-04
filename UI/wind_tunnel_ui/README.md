# Wind tunnel control UI — custom ESP32

See the [repository README](../../README.md) for commissioning, protocol, hardware safety and testing. Run `python -m pip install -r requirements.txt`, then `python main.py` from this folder. Simulation requires no ESP32. The two custom modes share a single USB serial connection. Do not upload custom firmware to your working FluidNC board unless you intend to replace FluidNC.

Data in `measurements/simulation/` and `measurements/demo/` is not experimental data. `measurements/real/` is reserved for implemented, validated physical sensor readings. FS7 acquisition and the supplied calibration are implemented; validate against hardware before experiments.

## Coarse sweep (measurement strategy, step 1)

The scan tab opens with the 14 × 13 coarse grid (`measurement_settings.py`: pitch 24.6 mm in X, 23.8 mm in Z, centred in the travel, so the margins are 12.1 mm and 12.2 mm). `backend/measurement/grid.py` builds it, `backend/measurement/sampling.py` takes the readings at each node (`sample_node`: n raw readings, mean, scatter, timestamps). A scan writes `measurements/<source>/scan_*.csv` (one row per node: i, j, x, z, mean, std, n, span, time) and `measurements/<source>/raw/scan_*_raw.csv` (every reading with its time).

## Baseline (sigma and T_int)

After homing, the **Automatic scan** tab has a *Baseline* box. START BASELINE records the sensor for the chosen
duration (default 60 s) with the probe standing still, then computes sigma (after removing a linear trend) and T_int
(autocorrelation integral to the first zero crossing). Raw readings are saved in `measurements/<source>/baseline/`.
The result also shows the averaging time and number of readings needed for SE = 0.1 m/s; this recommendation is
used automatically to enforce a minimum sampling duration; `Samples / point` remains a lower bound. Cancel baseline stops it without losing the homed state.
Drift rate is not part of the baseline yet. Code: `backend/measurement/baseline.py`, `WindTunnelController.run_baseline`.
