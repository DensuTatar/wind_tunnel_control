"""Application service: GUI knows only these methods and emitted events."""
import csv
import math
from datetime import datetime, timezone
import json
from pathlib import Path
import threading
import time
from .contracts import Position, MachineLimits, ScanPlan, SensorTimeout
from .simulators import SimulatedMotion, SimulatedSensor
from .measurement.sampling import sample_node, record_for
from .measurement.baseline import analyze_baseline, recommend_sampling, node_standard_error
from .measurement import refinement as ref
from measurement_settings import BASELINE_MIN_INTERVAL_S, SE_TARGET_MS, MAX_READINGS_PER_NODE
from .custom_esp32_adapter import CustomESP32, SharedSensor
from machine_settings import MAX_FEED, RECOVERY_MAX_MM
from uuid import uuid4


def _volts(u):
    """CSV text for a raw sensor voltage: 6 decimals (sub-mV), empty if the source has none."""
    return "" if u is None else f"{u:.6f}"


class WindTunnelController:
    def __init__(self, on_event, limits: MachineLimits | None = None, output_dir="measurements"):
        self.notify = on_event
        self.limits = limits or MachineLimits()
        self.output_dir = Path(output_dir)
        self.motion = None
        self.sensor = None
        self.mode = None
        self.cancel = threading.Event()
        self.baseline_cancel = threading.Event()   # soft cancel for the baseline; does not touch machine state
        self.baseline = None
        self.last_sweep_path = None     # CSV of the last finished coarse sweep (refinement starts from it)
        self.records = []
        self.homed = False
        self.connected = False
        self._sensor_connected = False

    def connect(self, mode: str, motion_port: str = ""):
        self.disconnect()
        self.cancel.clear()
        if mode == "Simulation":
            motion = SimulatedMotion()
            sensor = SimulatedSensor(motion)
        elif mode in ("Custom ESP32 movement only", "Custom ESP32 + sensors"):
            if not motion_port.strip():
                raise ValueError("Select the custom ESP32 USB port")
            motion = CustomESP32(motion_port)
            sensor = SharedSensor(motion) if mode == "Custom ESP32 + sensors" else None
        else:
            raise ValueError(f"Unsupported mode {mode}")
        try:
            motion.connect()
            if sensor:
                sensor.connect()
        except Exception:
            motion.disconnect()
            if sensor:
                sensor.disconnect()
            raise
        self.motion, self.sensor = motion, sensor
        self.mode = mode
        self.connected = True
        self._sensor_connected = sensor is not None
        self.homed = False
        self.source = "SIMULATION" if mode == "Simulation" else (motion.sensor_mode if sensor else "MOVEMENT_ONLY")
        self.notify("connected", {"mode": mode, "sensor": self._sensor_connected, "source": self.source,
                                  "motion_enabled": getattr(motion, "motion_enabled", True)})

    def disconnect(self):
        self.cancel.set()
        if self.motion:
            self.motion.disconnect()
        if self.sensor:
            self.sensor.disconnect()
        self.motion, self.sensor = None, None
        self.baseline = None
        self.last_sweep_path = None
        self.connected = False
        self.homed = False
        self._sensor_connected = False
        self.notify("disconnected", None)

    def home(self):
        self._require_motion()
        self._check_cancel()
        self.homed = False
        self.notify("activity", "Homing")
        p = self.motion.home(self.cancel)
        self._check_cancel()
        self.limits.validate(p)
        self.homed = True
        self.notify("position", p)
        self.notify("activity", "Ready")

    def move_to(self, x_mm: float, z_mm: float, feed_mm_min: float):
        self._require_homed()
        p = Position(x_mm, z_mm)
        self.limits.validate(p)
        if not (1 <= feed_mm_min <= MAX_FEED):
            raise ValueError(f"Feed must be between 1 and {MAX_FEED:g} mm/min")
        self.notify("activity", "Moving")
        try:
            actual = self.motion.move_to(p, feed_mm_min, self.cancel)
        except Exception:
            self.homed = False
            raise
        self._check_cancel()
        self.notify("position", actual)
        self.notify("activity", "Ready")

    def recover(self, axis: str, distance_mm: float):
        self._require_motion()
        self._check_cancel()
        if self.homed:
            raise RuntimeError('Homing bypass is only for an unhomed machine')
        if axis not in ('X', 'Z') or not (0.1 <= distance_mm <= RECOVERY_MAX_MM):
            raise ValueError('Homing bypass axis or distance out of range')
        self.notify("activity", "Homing bypass movement")
        try:
            self.motion.recover(axis, distance_mm, self.cancel)
            self._check_cancel()
        finally:
            self.homed = False
        self.notify("activity", "Homing bypass complete — home before normal operation")

    def read_once(self):
        self._require_motion()
        if not self.sensor:
            raise RuntimeError("No sensor adapter connected")
        self._check_cancel()
        reading = self.sensor.sample()
        self._check_cancel()
        pos = self.motion.get_status().position
        if pos is None:
            self.homed = False
        self._check_cancel()
        self.notify("measurement", {"reading": reading, "position": pos})
        return reading

    @staticmethod
    def _baseline_summary(result, rec, source):
        return {"timestamp": datetime.now(timezone.utc).isoformat(timespec="seconds"), "source": source,
                "n_readings": result.n, "duration_s": result.duration_s, "fs_hz": result.fs_hz,
                "mean_ms": result.mean_ms, "sigma_ms": result.sigma_ms, "t_int_s": result.t_int_s,
                "se_target_ms": rec.se_target_ms, "n_eff_required": rec.n_eff_required,
                "t_avg_s": rec.t_avg_s, "recommended_n": rec.n_readings}

    def _link_diagnostic(self, exc, where):
        """A MEASURE reply was missing: tell the GUI log what the link showed and keep a line in
        <source>/link_diagnostics.log so several runs can be compared."""
        text = f"{where}: {exc}" + (f" -- {exc.detail}" if getattr(exc, "detail", "") else "")
        self.notify("link_diagnostic", {"text": text})
        try:
            folder = self.output_dir / self.source.lower()
            folder.mkdir(parents=True, exist_ok=True)
            with (folder / "link_diagnostics.log").open("a", encoding="utf-8") as f:
                f.write(datetime.now(timezone.utc).isoformat(timespec="seconds") + "  " + text + "\n")
        except OSError:
            pass                                    # diagnostics must never break a measurement

    def _map_plan(self, stage, positions, reset=False):
        """Tell the GUI map which nodes are going to be visited (x, z in mm). stage: coarse / context / centre / midpoint."""
        self.notify("map_plan", {"stage": stage, "reset": reset, "points": [(float(x), float(z)) for x, z in positions]})

    def _map_visit(self, x, z, ok):
        """Tell the GUI map that the planned node (x, z) has been reached (ok=False: sensor failed there)."""
        self.notify("map_visit", {"x": float(x), "z": float(z), "ok": bool(ok)})

    def run_scan(self, plan: ScanPlan):
        """Stop-and-go scan: move, settle, take plan.samples_per_point readings, repeat.

        Writes two CSVs: a node summary (one row per node: mean, scatter, window span)
        and, in a raw/ subfolder, every individual reading with its time. The raw data is
        what the baseline analysis (sigma, T_int, drift) and the pooled-sigma check need.
        """
        self._require_homed()
        if not self.sensor:
            return self.run_dry_scan(plan)
        plan.validate(self.limits)
        self.records = []
        baseline = self.baseline[0] if self.baseline else None
        # The baseline is advisory; the operator selects the exact raw reading count.
        folder = self.output_dir / self.source.lower()
        raw_folder = folder / "raw"
        raw_folder.mkdir(parents=True, exist_ok=True)
        stem = "scan_" + datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid4().hex[:8]
        filename = folder / (stem + ".csv")
        raw_filename = raw_folder / (stem + "_raw.csv")
        total = plan.nx * plan.nz
        failed = 0
        if baseline:     # sigma and T_int used for n_eff / se in this file, kept next to it for later analysis
            summary = self._baseline_summary(*self.baseline, self.source)
            # the sweep settings travel with the baseline so a later refinement can reuse exactly the same N, settle and feed
            summary["sweep"] = {"nx": plan.nx, "nz": plan.nz, "x_start": plan.x_start, "x_end": plan.x_end,
                                "z_start": plan.z_start, "z_end": plan.z_end, "settle_s": plan.settle_s,
                                "samples_per_point": plan.samples_per_point, "feed_mm_min": plan.feed_mm_min}
            (folder / (stem + "_baseline.json")).write_text(json.dumps(summary, indent=2), encoding="utf-8")
        self._map_plan("coarse", [(p.x_mm, p.z_mm) for _, _, p in plan.nodes()], reset=True)
        self.notify("scan_progress", {"done": 0, "total": total})
        self.notify("activity", "Scanning")
        t_scan0 = time.perf_counter()   # t_s columns are seconds since the start of the scan
        try:
            with filename.open("w", newline="", encoding="utf-8") as f, \
                 raw_filename.open("w", newline="", encoding="utf-8") as fr:
                writer, raw_writer = csv.writer(f), csv.writer(fr)
                writer.writerow(["timestamp", "i", "j", "x_mm", "z_mm", "speed_ms", "speed_std_ms",
                                 "n_readings", "span_s", "t_s", "n_eff", "se_ms", "se_target_met", "source", "status", "voltage_v"])
                raw_writer.writerow(["i", "j", "k", "t_s", "speed_ms", "voltage_v"])
                for done, (i, j, position) in enumerate(plan.nodes(), 1):
                    self._check_cancel()
                    planned = position
                    position = self.motion.move_to(position, plan.feed_mm_min, self.cancel)
                    self.notify("position", position)
                    self._sleep_interruptibly(plan.settle_s)
                    try:
                        node = sample_node(self.sensor, plan.samples_per_point, self.cancel,
                                           interval_s=BASELINE_MIN_INTERVAL_S if baseline else 0.0)
                    except SensorTimeout as exc:
                        node = None      # skip this node (partial readings are discarded), flag it, carry on
                        self._link_diagnostic(exc, f"coarse sweep node ({i}, {j})")
                    self._check_cancel()
                    self._map_visit(planned.x_mm, planned.z_mm, node is not None)
                    if node is None:
                        failed += 1
                        writer.writerow([datetime.now(timezone.utc).isoformat(timespec="milliseconds"), i, j,
                                         position.x_mm, position.z_mm, "", "", 0, "",
                                         f"{time.perf_counter() - t_scan0:.4f}", "", "", "", self.source, "SENSOR_FAILED", ""])
                        f.flush()
                        self.notify("node_failed", {"i": i, "j": j, "position": position})
                        self.notify("scan_progress", {"done": done, "total": total})
                        continue
                    n_eff, se = node_standard_error(node.n, node.span_s, baseline.sigma_ms, baseline.t_int_s) if baseline else (None, None)
                    reading = node.summary()
                    writer.writerow([node.timestamp, i, j, position.x_mm, position.z_mm,
                                     node.mean_speed_ms, node.std_speed_ms, node.n,
                                     f"{node.span_s:.4f}", f"{node.t_mid_s - t_scan0:.4f}",
                                     n_eff, se, se <= SE_TARGET_MS if se is not None else None, self.source, "OK",
                                     _volts(node.mean_voltage_v)])
                    for k, (r, t) in enumerate(zip(node.readings, node.times_s)):
                        raw_writer.writerow([i, j, k, f"{t - t_scan0:.4f}", r.speed_ms, _volts(r.voltage_v)])
                    f.flush(); fr.flush()
                    self.records.append((position, reading))
                    self.notify("measurement", {"reading": reading, "position": position})
                    self.notify("scan_progress", {"done": done, "total": total})
            self.last_sweep_path = filename.resolve()
            self.notify("scan_finished", {"path": str(filename.resolve()), "raw_path": str(raw_filename.resolve()),
                                          "count": total, "failed": failed})
        except Exception:
            self.homed = False  # conservative on communication or motion failure
            raise
        finally:
            self.notify("activity", "Ready / inspect machine if stopped")

    # ------------------------------------------------------------------------------------ refinement

    def prepare_refinement(self, sweep_path=None):
        """Check everything that can be checked BEFORE any movement and load the sweep to refine.

        Uses the last finished coarse sweep, or the given scan CSV. Raises RuntimeError / ValueError with a
        message for the operator (for example 'Run a baseline first')."""
        self._require_motion()
        if not self.sensor:
            raise RuntimeError("Refinement needs a sensor (choose Simulation or Custom ESP32 + sensors)")
        if self.baseline is None:
            raise RuntimeError("Run a baseline first: the refinement needs sigma and T_int to judge the nodes.")
        path = sweep_path or self.last_sweep_path
        if path is None:
            raise RuntimeError("Run a coarse sweep first, or load a scan CSV in the advanced refinement settings.")
        sweep = ref.load_sweep(path)
        if sweep.source.upper() != self.source.upper():
            raise RuntimeError(f"This sweep was recorded with source {sweep.source}, but you are connected as "
                               f"{self.source}. Refine with the same setup.")
        s = sweep.settings
        if not (1 <= int(s["samples_per_point"]) <= MAX_READINGS_PER_NODE and 0 <= float(s["settle_s"]) <= 120
                and 1 <= float(s["feed_mm_min"]) <= MAX_FEED):
            raise ValueError("The stored sweep settings (N, settle, feed) are out of range")
        return sweep

    def run_refinement(self, sweep, params):
        """Refinement round 1 (see backend/measurement/refinement.py for the rules).

        analysis (no movement) -> home -> centres of flagged + spot-check cells (nearest-neighbour path) ->
        centre test -> edge midpoints of the cells that fail (nearest-neighbour path). N, settle and feed are
        those of the coarse sweep. Files (folder <source>/): refinement_*.csv (new nodes), *_decisions.csv
        (every cell), *_combined.csv (coarse + new nodes), *_report.json, *_baseline.json, raw/*_raw.csv.
        The probe stays where it ends."""
        self._require_motion()
        if not self.sensor:
            raise RuntimeError("Refinement needs a sensor (choose Simulation or Custom ESP32 + sensors)")
        analysis = ref.analyse(sweep, params)          # validates the parameters; takes milliseconds
        warnings = ref.threshold_warnings(sweep, params)
        n, settle_s, feed = int(sweep.settings["samples_per_point"]), float(sweep.settings["settle_s"]), float(sweep.settings["feed_mm_min"])
        sigma, t_int = sweep.sigma_ms, sweep.t_int_s
        centres = ref.centre_targets(analysis)
        for t in centres:
            self.limits.validate(Position(t.x_mm, t.z_mm))
        folder = self.output_dir / self.source.lower()
        (folder / "raw").mkdir(parents=True, exist_ok=True)
        stem = "refinement_" + datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid4().hex[:8]
        paths = {"refinement": folder / (stem + ".csv"), "decisions": folder / (stem + "_decisions.csv"),
                 "combined": folder / (stem + "_combined.csv"), "report": folder / (stem + "_report.json"),
                 "baseline": folder / (stem + "_baseline.json"), "raw": folder / "raw" / (stem + "_raw.csv")}
        paths["baseline"].write_text(json.dumps(sweep.baseline, indent=2), encoding="utf-8")
        new_rows, failed_nodes = [], []
        completed = False
        pos = (0.0, 0.0)
        # map: the coarse grid as background, then the centre leg (its path is fixed now)
        self._map_plan("context", [(nd.x_mm, nd.z_mm) for nd in sweep.nodes.values()], reset=True)
        centre_order = ref.nearest_neighbour_order(pos, centres)
        self._map_plan("centre", [(t.x_mm, t.z_mm) for t in centre_order])
        self.notify("refinement_started", {"cells": len(analysis.cells), "flagged": len(analysis.flagged),
                                            "spot": len(analysis.spot), "seed": analysis.seed, "warnings": warnings})
        try:
            self.home()                                  # recalibrates the position; the plan above is already made
            self.notify("activity", "Refinement")
            t0 = time.perf_counter()                     # t_s columns: seconds since the refinement started moving

            with paths["refinement"].open("w", newline="", encoding="utf-8") as f, \
                 paths["raw"].open("w", newline="", encoding="utf-8") as fr:
                writer = csv.DictWriter(f, fieldnames=ref.NODE_COLUMNS)
                writer.writeheader()
                raw_writer = csv.writer(fr)
                raw_writer.writerow(ref.RAW_COLUMNS)

                def visit(target):
                    """Move, settle, sample N readings. Returns (speed, se) or None if the sensor timed out."""
                    self._check_cancel()
                    position = self.motion.move_to(Position(target.x_mm, target.z_mm), feed, self.cancel)
                    self.notify("position", position)
                    self._sleep_interruptibly(settle_s)
                    try:
                        node = sample_node(self.sensor, n, self.cancel, interval_s=BASELINE_MIN_INTERVAL_S)
                    except SensorTimeout as exc:
                        node = None
                        self._link_diagnostic(exc, f"refinement node ({target.i:g}, {target.j:g})")
                    self._check_cancel()
                    self._map_visit(target.x_mm, target.z_mm, node is not None)
                    row = {"timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                           "stage": target.stage, "cell": target.cell_label, "i": f"{target.i:g}", "j": f"{target.j:g}",
                           "x_mm": position.x_mm, "z_mm": position.z_mm, "source": self.source}
                    if node is None:
                        row.update(speed_ms="", speed_std_ms="", n_readings=0, span_s="", t_s=f"{time.perf_counter() - t0:.4f}",
                                   n_eff="", se_ms="", se_target_met="", status="SENSOR_FAILED", voltage_v="")
                        result = None
                        failed_nodes.append({"stage": target.stage, "i": target.i, "j": target.j, "cell": target.cell_label})
                        self.notify("node_failed", {"i": f"{target.i:g}", "j": f"{target.j:g}", "position": position})
                    else:
                        n_eff, se = node_standard_error(node.n, node.span_s, sigma, t_int)
                        row.update(timestamp=node.timestamp, speed_ms=node.mean_speed_ms, speed_std_ms=node.std_speed_ms,
                                   n_readings=node.n, span_s=f"{node.span_s:.4f}", t_s=f"{node.t_mid_s - t0:.4f}",
                                   n_eff=n_eff, se_ms=se, se_target_met=se <= SE_TARGET_MS, status="OK",
                                   voltage_v=_volts(node.mean_voltage_v))
                        for k, (r, t) in enumerate(zip(node.readings, node.times_s)):
                            raw_writer.writerow([target.stage, f"{target.i:g}", f"{target.j:g}", k, f"{t - t0:.4f}",
                                                 r.speed_ms, _volts(r.voltage_v)])
                        result = (node.mean_speed_ms, se)
                        self.notify("measurement", {"reading": node.summary(), "position": position})
                    writer.writerow(row); new_rows.append(row)
                    f.flush(); fr.flush()
                    return result

                # leg 1: centres of flagged and spot-check cells, path fixed in advance, starting at home
                order = centre_order
                self.notify("refinement_progress", {"stage": "centres", "done": 0, "total": len(order)})
                for done, target in enumerate(order, 1):
                    result = visit(target)
                    pos = (target.x_mm, target.z_mm)
                    cell = target.cells[0]
                    ref.evaluate_cell(analysis, cell, None if result is None else result[0], None if result is None else result[1])
                    self.notify("refinement_progress", {"stage": "centres", "done": done, "total": len(order)})

                # leg 2: edge midpoints of the cells that failed the centre test, path planned now (needs the results)
                midpoints = ref.midpoint_targets(sweep, [c for c, info in analysis.cells.items() if info.refined])
                for t in midpoints:
                    self.limits.validate(Position(t.x_mm, t.z_mm))
                order = ref.nearest_neighbour_order(pos, midpoints)
                self._map_plan("midpoint", [(t.x_mm, t.z_mm) for t in order])
                self.notify("refinement_progress", {"stage": "midpoints", "done": 0, "total": len(order)})
                for done, target in enumerate(order, 1):
                    result = visit(target)
                    for cell in target.cells:
                        info = analysis.cells[cell]
                        if result is None:
                            info.midpoints_failed += 1
                        else:
                            info.midpoints_ok += 1
                    self.notify("refinement_progress", {"stage": "midpoints", "done": done, "total": len(order)})
            completed = True
        except Exception:
            self.homed = False   # conservative on communication, motion or stop, as in the coarse sweep
            raise
        finally:
            self._finish_refinement(sweep, analysis, paths, new_rows, failed_nodes, warnings, completed,
                                    {"n": n, "settle_s": settle_s, "feed_mm_min": feed})
            self.notify("activity", "Ready / inspect machine if stopped")

    def _finish_refinement(self, sweep, analysis, paths, new_rows, failed_nodes, warnings, completed, used):
        """Write decisions, combined file and report (also after a stop, with whatever was measured)."""
        try:
            ref.write_decisions_csv(paths["decisions"], analysis)
            ref.write_combined_csv(paths["combined"], sweep, new_rows)
            summary = ref.summarise(analysis)
            p = analysis.params
            report = {"timestamp": datetime.now(timezone.utc).isoformat(timespec="seconds"), "completed": completed,
                      "source": self.source, "sweep_csv": str(sweep.path), "settings_from_sweep": used,
                      "parameters": {"k": p.k, "dU_tol_ms": p.du_tol_ms, "dU_int_ms": p.du_int_ms,
                                     "spot_fraction": p.spot_fraction, "n_miss_max": p.n_miss_max, "d_min_mm": p.d_min_mm,
                                     "seed": analysis.seed, "seed_was_fixed_by_user": p.seed is not None},
                      "summary": summary, "failed_nodes": failed_nodes, "warnings": warnings,
                      "n_new_nodes": len(new_rows),
                      "files": {k: str(v.resolve()) for k, v in paths.items()}}
            paths["report"].write_text(json.dumps(report, indent=2), encoding="utf-8")
            self.notify("refinement_finished", {"completed": completed, "summary": summary, "failed": failed_nodes,
                                                "warnings": warnings, "n_new_nodes": len(new_rows),
                                                "path": str(paths["refinement"].resolve()),
                                                "combined_path": str(paths["combined"].resolve()),
                                                "decisions_path": str(paths["decisions"].resolve()),
                                                "report_path": str(paths["report"].resolve())})
        except Exception as exc:    # never hide the original error of a stopped round
            self.notify("error", f"Refinement files could not be completed: {exc}")

    def run_baseline(self, duration_s: float):
        """Record the sensor for duration_s at the current (homed) position; compute sigma and T_int.

        The probe does not move. A sensor failure or cancel does NOT clear the homed flag,
        because the motion state is unaffected. Raw readings go to <source>/baseline/*.csv.
        """
        self._require_homed()
        if not self.sensor:
            raise RuntimeError("Baseline needs a sensor (choose Simulation or Custom ESP32 + sensors)")
        self.baseline_cancel.clear()

        class _Either:     # stops on the baseline cancel button or on the global software hold
            def __init__(me, a, b): me.a, me.b = a, b
            def is_set(me): return me.a.is_set() or me.b.is_set()
        stop = _Either(self.baseline_cancel, self.cancel)
        folder = self.output_dir / self.source.lower() / "baseline"
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / ("baseline_" + datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid4().hex[:8] + ".csv")
        self.notify("activity", "Baseline recording")
        self.notify("baseline_progress", {"elapsed": 0.0, "duration": duration_s})
        taken = [0, 0.0]          # readings so far and seconds since the first one, for the failure message

        def on_progress(elapsed):
            taken[1] = elapsed
            self.notify("baseline_progress", {"elapsed": elapsed, "duration": duration_s})

        def on_reading(reading):
            taken[0] += 1
            self.notify("baseline_reading", {"speed_ms": reading.speed_ms, "voltage_v": reading.voltage_v})
        try:
            try:
                rec = record_for(self.sensor, duration_s, stop, min_interval_s=BASELINE_MIN_INTERVAL_S,
                                 max_readings=max(200_000, math.ceil(duration_s / BASELINE_MIN_INTERVAL_S) + 2),
                                 on_progress=on_progress, on_reading=on_reading)
            except SensorTimeout as exc:
                self._link_diagnostic(exc, f"baseline after {taken[0]} readings (about {taken[1]:.0f} s of {duration_s:.0f} s)")
                raise
            result = analyze_baseline([t - rec.times_s[0] for t in rec.times_s], rec.speeds_ms)
            rec_n = recommend_sampling(result, SE_TARGET_MS)
            with path.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["k", "t_s", "speed_ms", "voltage_v"])
                for k, (r, t) in enumerate(zip(rec.readings, rec.times_s)):
                    w.writerow([k, f"{t - rec.times_s[0]:.6f}", r.speed_ms, _volts(r.voltage_v)])
            self.baseline = (result, rec_n)
            summary_path = path.with_suffix(".json")
            summary_path.write_text(json.dumps(self._baseline_summary(result, rec_n, self.source), indent=2), encoding="utf-8")
            self.notify("baseline_finished", {"result": result, "recommendation": rec_n, "path": str(path.resolve()),
                                              "summary_path": str(summary_path.resolve())})
        finally:
            self.notify("activity", "Ready")

    def request_cancel(self):
        """Stop a running baseline (soft, thread-safe). Machine state and homing are untouched."""
        self.baseline_cancel.set()

    def run_dry_scan(self, plan: ScanPlan):
        """Traverse the grid without sampling, creating CSVs or plotting data."""
        self._require_homed()
        plan.validate(self.limits)
        self.records = []
        total = plan.nx * plan.nz
        self._map_plan("coarse", [(p.x_mm, p.z_mm) for p in plan.points()], reset=True)
        self.notify("scan_progress", {"done": 0, "total": total})
        self.notify("activity", "Movement-only grid test")
        try:
            for i, position in enumerate(plan.points(), 1):
                self._check_cancel()
                reported = self.motion.move_to(position, plan.feed_mm_min, self.cancel)
                self.notify("position", reported)
                self._sleep_interruptibly(plan.settle_s)
                self._check_cancel()
                self._map_visit(position.x_mm, position.z_mm, True)
                self.notify("scan_progress", {"done": i, "total": total})
            self.notify("dry_scan_finished", {"count": total})
            self.notify("activity", "Ready")
        except Exception:
            self.homed = False
            raise

    def prepare_operation(self):
        self.cancel.clear()

    def request_hold(self):
        """Thread-safe, best-effort SOFTWARE hold; not an emergency stop."""
        self.cancel.set()
        if self.motion:
            try:
                self.motion.feed_hold()
            except Exception as e:
                self.notify("error", f"Feed hold could not be delivered: {e}")
        self.homed = False  # conservative: re-home or verify state before further motion
        self.notify("activity", "STOP / HOLD — verify before continuing")

    def _require_motion(self):
        if not self.connected or not self.motion:
            raise RuntimeError("Connect the motion controller first")

    def _require_homed(self):
        self._require_motion()
        self._check_cancel()
        if not self.homed:
            raise RuntimeError("Home and verify the traverser first")

    def _check_cancel(self):
        if self.cancel.is_set():
            raise InterruptedError("Scan stopped by user")

    def _sleep_interruptibly(self, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self._check_cancel()
            time.sleep(min(0.05, end - time.monotonic()))

    def refresh_status(self):
        self._require_motion()
        try:
            status = self.motion.get_status()
        except Exception:
            self.homed = False
            raise
        if status.state not in ("Idle", "Run", "Home", "Jog") or status.position is None:
            self.homed = False
        self.notify("machine_status", status)
        if status.position is not None:
            self.notify("position", status.position)
