"""FS7 EvaKit calibration: sensor output voltage U [V] <-> air speed v [m/s].

The ESP32 reports the raw sensor voltage; this is the only place where it becomes m/s.
The supplied formula is  U = U0 * sqrt(1 + K * v**N),  i.e.
    v = ((U - U0) * (U + U0) / (K * U0**2)) ** (1 / N)
Constants: measurement_settings.py (FS7_U0_V, FS7_K, FS7_N).
"""
import math
from measurement_settings import FS7_U0_V, FS7_K, FS7_N


def voltage_to_speed(u_v: float) -> float:
    """Air speed [m/s] for a sensor output voltage [V].

    At or below the zero-flow voltage U0 the fractional power is undefined, so the speed is
    reported as 0 (never negative). The raw voltage still shows what happened below U0.
    """
    q = (u_v - FS7_U0_V) * (u_v + FS7_U0_V) / (FS7_K * FS7_U0_V ** 2)
    if math.isnan(q):
        return math.nan
    return 0.0 if q <= 0.0 else q ** (1.0 / FS7_N)


def speed_to_voltage(speed_ms: float) -> float:
    """Inverse of voltage_to_speed (used by the simulator and the tests). Speeds <= 0 give U0."""
    return FS7_U0_V * math.sqrt(1.0 + FS7_K * max(speed_ms, 0.0) ** FS7_N)
