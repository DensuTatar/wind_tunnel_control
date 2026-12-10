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
from .measurement.baseline import analyze_baseline, recommend_sampling
from measurement_settings import BASELINE_MIN_INTERVAL_S, SE_TARGET_MS
from .custom_esp32_adapter import CustomESP32, SharedSensor
from machine_settings import MAX_FEED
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
            (folder / (stem + "_baseline.json")).write_text(
                json.dumps(self._baseline_summary(*self.baseline, self.source), indent=2), encoding="utf-8")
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
                    position = self.motion.move_to(position, plan.feed_mm_min, self.cancel)
                    self.notify("position", position)
                    self._sleep_interruptibly(plan.settle_s)
                    try:
                        node = sample_node(self.sensor, plan.samples_per_point, self.cancel,
                                           interval_s=BASELINE_MIN_INTERVAL_S if baseline else 0.0)
                    except SensorTimeout:
                        node = None      # skip this node (partial readings are discarded), flag it, carry on
                    self._check_cancel()
                    if node is None:
                        failed += 1
                        writer.writerow([datetime.now(timezone.utc).isoformat(timespec="milliseconds"), i, j,
                                         position.x_mm, position.z_mm, "", "", 0, "",
                                         f"{time.perf_counter() - t_scan0:.4f}", "", "", "", self.source, "SENSOR_FAILED", ""])
                        f.flush()
                        self.notify("node_failed", {"i": i, "j": j, "position": position})
                        self.notify("scan_progress", {"done": done, "total": total})
                        continue
                    n_eff = min(node.n, max(1.0, node.span_s / (2 * baseline.t_int_s))) if baseline else None
                    se = baseline.sigma_ms / math.sqrt(n_eff) if baseline else None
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
            self.notify("scan_finished", {"path": str(filename.resolve()), "raw_path": str(raw_filename.resolve()),
                                          "count": total, "failed": failed})
        except Exception:
            self.homed = False  # conservative on communication or motion failure
            raise
        finally:
            self.notify("activity", "Ready / inspect machine if stopped")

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
        try:
            rec = record_for(self.sensor, duration_s, stop, min_interval_s=BASELINE_MIN_INTERVAL_S, max_readings=max(200_000, math.ceil(duration_s / BASELINE_MIN_INTERVAL_S) + 2),
                             on_progress=lambda e: self.notify("baseline_progress", {"elapsed": e, "duration": duration_s}))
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
        self.notify("scan_progress", {"done": 0, "total": total})
        self.notify("activity", "Movement-only grid test")
        try:
            for i, position in enumerate(plan.points(), 1):
                self._check_cancel()
                reported = self.motion.move_to(position, plan.feed_mm_min, self.cancel)
                self.notify("position", reported)
                self._sleep_interruptibly(plan.settle_s)
                self._check_cancel()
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
