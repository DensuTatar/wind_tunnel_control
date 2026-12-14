"""Take n raw readings at the current (stationary) position.

Works with any SensorPort (simulator or ESP32). Every reading is stamped with the
host high-resolution clock (time.perf_counter) when it arrives, so the averaging window (span) and the node
time are known. These raw, timestamped readings are also what the baseline analysis
(sigma, T_int, drift) will need later.
"""
import math
import statistics
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from ..contracts import Measurement


def _mean(values):
    nums = [v for v in values if v is not None and math.isfinite(v)]
    return sum(nums) / len(nums) if nums else None


@dataclass(frozen=True)
class NodeSample:
    readings: tuple          # raw Measurement objects, in order
    times_s: tuple           # time.perf_counter() [s] at which each reading arrived
    timestamp: str           # UTC ISO time of the first reading

    @property
    def n(self) -> int:
        return len(self.readings)

    @property
    def speeds_ms(self) -> tuple:
        return tuple(r.speed_ms for r in self.readings)

    @property
    def mean_speed_ms(self) -> float:
        return sum(self.speeds_ms) / self.n

    @property
    def std_speed_ms(self):
        """Sample standard deviation (n-1); None for a single reading."""
        return statistics.stdev(self.speeds_ms) if self.n > 1 else None

    @property
    def voltages_v(self) -> tuple:
        """Raw sensor voltage of each reading (None where the source has no voltage)."""
        return tuple(r.voltage_v for r in self.readings)

    @property
    def mean_voltage_v(self):
        """Mean of the raw voltages; None if the source reports none."""
        return _mean(self.voltages_v)

    @property
    def mean_pressure_pa(self):
        return _mean(r.pressure_pa for r in self.readings)

    @property
    def mean_temperature_c(self):
        return _mean(r.temperature_c for r in self.readings)

    @property
    def t_start_s(self) -> float:
        return self.times_s[0]

    @property
    def t_end_s(self) -> float:
        return self.times_s[-1]

    @property
    def t_mid_s(self) -> float:
        """Node time used for drift handling: middle of the averaging window."""
        return 0.5 * (self.t_start_s + self.t_end_s)

    @property
    def span_s(self) -> float:
        """Duration of the averaging window (first to last reading)."""
        return self.t_end_s - self.t_start_s

    def summary(self) -> Measurement:
        """Mean values as one Measurement (what the GUI and the CSV summary show)."""
        return Measurement(self.mean_speed_ms, self.mean_pressure_pa, self.mean_temperature_c, self.timestamp,
                           voltage_v=self.mean_voltage_v)


def _wait_until(due, cancelled, clock, sleep):
    """Sleep (in short, cancellable slices) until clock() reaches due."""
    while True:
        if cancelled is not None and cancelled.is_set():
            raise InterruptedError("Scan stopped by user")
        remaining = due - clock()
        if remaining <= 0:
            return
        sleep(min(0.02, remaining))


def _take(sensor, readings, times, clock):
    reading = sensor.sample()
    t = clock()
    if not math.isfinite(reading.speed_ms):
        raise ValueError("Non-finite speed reading")
    readings.append(reading)
    times.append(t)


def sample_node(sensor, n: int, cancelled: threading.Event | None = None, interval_s: float = 0.0,
                clock=time.perf_counter, sleep=time.sleep, min_span_s: float = 0.0) -> NodeSample:
    """Take at least n readings from sensor.sample(), optionally paced at one every interval_s.

    Raises InterruptedError if cancelled (no partial result is returned) and ValueError
    for n < 1 or a non-finite speed. Sensor errors propagate unchanged; retry policy
    belongs to the caller.
    """
    if n < 1:
        raise ValueError("n must be at least 1")
    readings, times = [], []
    stamp = ""
    if not math.isfinite(min_span_s) or min_span_s < 0:
        raise ValueError("Invalid minimum sampling span")
    while len(readings) < n or times[-1] - times[0] < min_span_s:
        k = len(readings)
        if cancelled is not None and cancelled.is_set():
            raise InterruptedError("Scan stopped by user")
        if k and interval_s > 0:
            _wait_until(times[0] + k * interval_s, cancelled, clock, sleep)
        _take(sensor, readings, times, clock)
        if k == 0:
            stamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
    return NodeSample(tuple(readings), tuple(times), stamp)


def record_for(sensor, duration_s: float, cancelled: threading.Event | None = None,
               min_interval_s: float = 0.0, max_readings: int = 200_000, on_progress=None, on_reading=None,
               clock=time.perf_counter, sleep=time.sleep) -> NodeSample:
    """Record readings back to back for duration_s seconds (the baseline recording).

    The reading rate is whatever the sensor path delivers, but never faster than one reading
    per min_interval_s (this also protects against an instantaneous simulator filling the
    memory). Stops early after max_readings. on_progress(elapsed_s) is called about every 0.5 s;
    on_reading(measurement) after every reading (live display).
    Raises InterruptedError if cancelled.
    """
    if duration_s <= 0:
        raise ValueError("duration_s must be positive")
    readings, times = [], []
    stamp = ""
    last_report = -1.0
    while True:
        k = len(readings)
        if cancelled is not None and cancelled.is_set():
            raise InterruptedError("Scan stopped by user")
        if k and min_interval_s > 0:
            _wait_until(times[0] + k * min_interval_s, cancelled, clock, sleep)
        _take(sensor, readings, times, clock)
        if on_reading is not None:
            on_reading(readings[-1])
        if k == 0:
            stamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        elapsed = times[-1] - times[0]
        if on_progress is not None and elapsed - last_report >= 0.5:
            on_progress(min(elapsed, duration_s)); last_report = elapsed
        if elapsed >= duration_s or len(readings) >= max_readings:
            return NodeSample(tuple(readings), tuple(times), stamp)
