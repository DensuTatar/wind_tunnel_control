"""Baseline analysis: turn one stationary recording into sigma and T_int (no drift here).

sigma  : scatter of the (detrended) readings [m/s]
T_int  : integral time scale = area under the autocorrelation up to its first zero crossing [s]
         (white noise gives dt/2, so the result never falls below that)
Both are properties of the flow and sensor, measured once, and then used for every node:
    N_eff = T_avg / (2 T_int),   SE = sigma / sqrt(N_eff)
Inverting this gives the averaging time needed for a target SE (recommend_sampling).
"""
from dataclasses import dataclass
import math
import numpy as np
from measurement_settings import SE_TARGET_MS, READINGS_PER_NODE


@dataclass(frozen=True)
class BaselineResult:
    n: int
    duration_s: float
    fs_hz: float            # mean reading rate
    mean_ms: float
    sigma_ms: float
    t_int_s: float

    @property
    def n_eff(self) -> float:
        return self.duration_s / (2 * self.t_int_s)

    @property
    def se_ms(self) -> float:
        """Standard error of the baseline mean itself (information only)."""
        return self.sigma_ms / math.sqrt(max(self.n_eff, 1.0))


@dataclass(frozen=True)
class SamplingRecommendation:
    se_target_ms: float
    n_eff_required: float
    t_avg_s: float
    n_readings: int


def analyze_baseline(times_s, speeds_ms) -> BaselineResult:
    t = np.asarray(times_s, dtype=float)
    v = np.asarray(speeds_ms, dtype=float)
    n = len(v)
    if n < 10 or len(t) != n:
        raise ValueError("Baseline needs at least 10 readings")
    duration = float(t[-1] - t[0])
    if duration <= 0:
        raise ValueError("Baseline readings have no time span")
    dt = duration / (n - 1)
    # remove a linear trend first so slow drift does not inflate sigma or stretch T_int
    coeff = np.polyfit(t - t[0], v, 1)
    r = v - np.polyval(coeff, t - t[0])
    sigma = float(np.std(r, ddof=1))
    if sigma <= np.finfo(float).eps * max(1.0, float(np.max(np.abs(v)))) * 8:
        return BaselineResult(n, duration, 1 / dt, float(v.mean()), 0.0, dt / 2)
    # autocorrelation by FFT (zero padded), biased estimator, up to half the record
    f = np.fft.rfft(r, 2 * n)
    acf = np.fft.irfft(f * np.conj(f))[: n // 2]
    acf = acf / acf[0]
    below = np.nonzero(acf <= 0)[0]
    k_zero = int(below[0]) if len(below) else len(acf)
    t_int = dt * (0.5 + float(np.sum(acf[1:k_zero])))
    return BaselineResult(n, duration, 1 / dt, float(v.mean()), sigma, max(t_int, dt / 2))


def recommend_sampling(result: BaselineResult, se_target_ms: float = SE_TARGET_MS,
                       n_min: int = READINGS_PER_NODE) -> SamplingRecommendation:
    """T_avg = max(n_min/fs, 2 T_int N_req) with N_req = max(1, (sigma/SE_target)^2)."""
    if se_target_ms <= 0 or n_min < 1:
        raise ValueError("Positive SE target and sample count required")
    n_req = max(1.0, (result.sigma_ms / se_target_ms) ** 2)
    t_avg = max(n_min / result.fs_hz, 2 * result.t_int_s * n_req)
    return SamplingRecommendation(se_target_ms, n_req, t_avg, max(n_min, math.ceil(t_avg * result.fs_hz)))


def node_standard_error(n: int, span_s: float, sigma_ms: float, t_int_s: float):
    """(n_eff, SE) of a node mean from the baseline sigma and T_int.

    n_eff = min(n, max(1, span / (2 T_int))): readings closer together than ~T_int are not independent.
    SE = sigma / sqrt(n_eff). Used by the coarse sweep and by the refinement, so both report the same SE."""
    n_eff = min(n, max(1.0, span_s / (2 * t_int_s)))
    return n_eff, sigma_ms / math.sqrt(n_eff)
