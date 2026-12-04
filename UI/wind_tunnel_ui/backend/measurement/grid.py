"""Coarse measurement grid: node counts and pitch, centred in the machine travel.

i = node index along X (horizontal), j = node index along Z (vertical), both from 0
at the lower-left (home) side. Visiting order is serpentine, row by row along X
(ScanPlan.nodes()).
"""
from dataclasses import dataclass
from ..contracts import MachineLimits, ScanPlan
from machine_settings import INITIAL_FEED
from measurement_settings import COARSE_NX, COARSE_NZ, COARSE_DX_MM, COARSE_DZ_MM, READINGS_PER_NODE, SETTLE_S


@dataclass(frozen=True)
class GridSpec:
    nx: int = COARSE_NX
    nz: int = COARSE_NZ
    dx_mm: float = COARSE_DX_MM
    dz_mm: float = COARSE_DZ_MM
    x0_mm: float | None = None   # position of node (0, 0); None = centre the grid in the travel
    z0_mm: float | None = None

    @property
    def span_x_mm(self) -> float:
        return (self.nx - 1) * self.dx_mm

    @property
    def span_z_mm(self) -> float:
        return (self.nz - 1) * self.dz_mm

    def origin(self, limits: MachineLimits):
        x0 = self.x0_mm if self.x0_mm is not None else limits.x_min + (limits.x_max - limits.x_min - self.span_x_mm) / 2
        z0 = self.z0_mm if self.z0_mm is not None else limits.z_min + (limits.z_max - limits.z_min - self.span_z_mm) / 2
        return round(x0, 4), round(z0, 4)

    def to_scan_plan(self, limits: MachineLimits | None = None, settle_s: float = SETTLE_S,
                     samples_per_point: int = READINGS_PER_NODE, feed_mm_min: float = INITIAL_FEED) -> ScanPlan:
        limits = limits or MachineLimits()
        x0, z0 = self.origin(limits)
        plan = ScanPlan(x0, round(x0 + self.span_x_mm, 4), z0, round(z0 + self.span_z_mm, 4),
                        self.nx, self.nz, settle_s, samples_per_point, feed_mm_min)
        plan.validate(limits)   # raises ValueError if the grid does not fit the travel
        return plan
