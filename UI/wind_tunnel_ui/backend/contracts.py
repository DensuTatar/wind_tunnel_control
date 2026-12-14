"""Stable API boundaries: no Qt, pyserial, or hardware specifics here."""
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Protocol, Callable
import threading
from machine_settings import X_MIN, X_MAX, Z_MIN, Z_MAX, MAX_FEED, INITIAL_FEED
from measurement_settings import SETTLE_S, READINGS_PER_NODE, MAX_READINGS_PER_NODE


@dataclass(frozen=True)
class Position:
    x_mm: float
    z_mm: float


class SensorTimeout(RuntimeError):
    """No MEASURE reply in time. The serial link was resynchronised, so the session is still usable.

    detail (optional): what the link showed while waiting, for the event log and diagnostics file."""
    detail = ""


@dataclass(frozen=True)
class Measurement:
    speed_ms: float
    pressure_pa: float | None = None
    temperature_c: float | None = None
    timestamp: str = ""
    voltage_v: float | None = None   # raw FS7 output voltage the speed was computed from (None for sources without one)

    def __post_init__(self):
        if not self.timestamp:
            object.__setattr__(self, "timestamp", datetime.now(timezone.utc).isoformat(timespec="seconds"))


@dataclass(frozen=True)
class MachineStatus:
    state: str
    position: Position | None = None


@dataclass(frozen=True)
class MachineLimits:
    x_min: float = X_MIN
    x_max: float = X_MAX
    z_min: float = Z_MIN
    z_max: float = Z_MAX

    def validate(self, pos: Position) -> None:
        if not (self.x_min <= pos.x_mm <= self.x_max and self.z_min <= pos.z_mm <= self.z_max):
            raise ValueError(f"Target ({pos.x_mm}, {pos.z_mm}) mm outside configured limits")


@dataclass(frozen=True)
class ScanPlan:
    x_start: float
    x_end: float
    z_start: float
    z_end: float
    nx: int
    nz: int
    settle_s: float = SETTLE_S
    samples_per_point: int = READINGS_PER_NODE
    feed_mm_min: float = INITIAL_FEED

    def validate(self, limits: MachineLimits) -> None:
        if self.nx < 2 or self.nz < 2 or self.nx > 51 or self.nz > 51:
            raise ValueError("Grid counts must be between 2 and 51")
        if self.x_start > self.x_end or self.z_start > self.z_end:
            raise ValueError("Scan start must not exceed scan end")
        for x in (self.x_start, self.x_end):
            for z in (self.z_start, self.z_end):
                limits.validate(Position(x, z))
        if not 0 <= self.settle_s <= 120 or not 1 <= self.samples_per_point <= MAX_READINGS_PER_NODE:
            raise ValueError("Invalid settling time or sample count")
        if not 1 <= self.feed_mm_min <= MAX_FEED:
            raise ValueError(f"Requested feed must be 1–{MAX_FEED:g} mm/min")

    def nodes(self):
        """Serpentine order; yields (i, j, Position): i = X index, j = Z index, both from 0."""
        xs = [self.x_start + (self.x_end-self.x_start)*i/(self.nx-1) for i in range(self.nx)]
        zs = [self.z_start + (self.z_end-self.z_start)*j/(self.nz-1) for j in range(self.nz)]
        for j, z in enumerate(zs):
            for i in (range(self.nx) if j % 2 == 0 else range(self.nx-1, -1, -1)):
                yield i, j, Position(xs[i], z)

    def points(self):
        for _, _, position in self.nodes():
            yield position


class MotionPort(Protocol):
    homed: bool
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def home(self, cancelled: threading.Event) -> Position: ...
    def move_to(self, position: Position, feed_mm_min: float, cancelled: threading.Event) -> Position: ...
    def get_status(self) -> MachineStatus: ...
    def feed_hold(self) -> None: ...


class SensorPort(Protocol):
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def sample(self) -> Measurement: ...


EventHandler = Callable[[str, object], None]
