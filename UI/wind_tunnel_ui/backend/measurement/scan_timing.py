"""Read-only estimate of the stop-and-go coarse sweep, using its actual ScanPlan."""
from dataclasses import dataclass
import math
from ..contracts import ScanPlan, Position
from machine_settings import SCAN_ACCELERATION_MM_S2, SCAN_POINT_OVERHEAD_S
from measurement_settings import BASELINE_MIN_INTERVAL_S, SCAN_FALLBACK_READING_HZ


@dataclass(frozen=True)
class ScanTiming:
    distance_mm: float
    travel_s: float
    settle_s: float
    sampling_s: float
    overhead_s: float
    includes_approach: bool
    reading_hz: float | None
    node_seconds: tuple

    @property
    def total_s(self):
        return self.travel_s + self.settle_s + self.sampling_s + self.overhead_s


def travel_seconds(distance_mm, feed_mm_min, acceleration_mm_s2=SCAN_ACCELERATION_MM_S2):
    """Ideal rest-to-rest triangular/trapezoidal velocity profile."""
    v = feed_mm_min / 60.0
    a = acceleration_mm_s2
    if distance_mm <= 0:
        return 0.0
    if distance_mm <= v * v / a:
        return 2 * math.sqrt(distance_mm / a)
    return distance_mm / v + v / a


def estimate_scan(plan: ScanPlan, start: Position | None = None, *,
                  dry=False, simulation=False, baseline_hz=None) -> ScanTiming:
    """Unknown starting position excludes approach; simulation uses its own short delays."""
    reading_hz = None if dry else min(1 / BASELINE_MIN_INTERVAL_S,
        baseline_hz if baseline_hz is not None and math.isfinite(baseline_hz) and baseline_hz > 0
        else (1 / BASELINE_MIN_INTERVAL_S if simulation else SCAN_FALLBACK_READING_HZ))
    sample_s = 0.0 if dry else plan.samples_per_point / reading_hz
    previous = start
    distance = travel = 0.0
    per_node = []
    for point in plan.points():
        d = 0.0 if previous is None else math.hypot(point.x_mm - previous.x_mm, point.z_mm - previous.z_mm)
        distance += d
        # Simulator sleeps for 6 x 25 ms for every move, even at the same coordinate.
        t = 0.15 if simulation else travel_seconds(d, plan.feed_mm_min)
        travel += t
        per_node.append(t + plan.settle_s + sample_s + SCAN_POINT_OVERHEAD_S)
        previous = point
    count = len(per_node)
    return ScanTiming(distance, travel, count * plan.settle_s, count * sample_s,
                      count * SCAN_POINT_OVERHEAD_S, start is not None, reading_hz, tuple(per_node))


def format_duration(seconds):
    seconds = max(0, math.ceil(seconds))
    h, rest = divmod(seconds, 3600)
    m, s = divmod(rest, 60)
    return f"{h} h {m:02d} min {s:02d} s" if h else f"{m} min {s:02d} s"
