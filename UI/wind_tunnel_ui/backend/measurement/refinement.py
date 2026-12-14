"""Refinement round 1: which cells need extra nodes, and where (pure logic: no hardware, no Qt).

The coarse sweep gives a grid of nodes. A *cell* is the rectangle between 4 neighbouring nodes
(14 x 13 nodes = 13 x 12 = 156 cells). The round works in these steps:

  1. Corner test (pre-filter). A pair of corners "differs" if
         |dU| > k * sqrt(SE1^2 + SE2^2)   and   |dU| > dU_tol.
     All 6 pairs of the 4 corners are checked. A cell is FLAGGED if one pair differs, or if a corner
     failed (SENSOR_FAILED).
  2. Spot checks: max(1, round(fraction * n_unflagged)) of the unflagged cells are drawn at random
     (seeded generator, seed saved) so features smaller than the node spacing can be noticed.
  3. The centres of all flagged and spot-check cells are measured.
  4. Centre test (decides on refinement). The corners predict U_hat = mean of the 4 corners;
         r = U_centre - U_hat,   SE_res = sqrt(SE_c^2 + sum_j (1/4)^2 SE_j^2).
     The cell is refined if |r| > k * SE_res and |r| > dU_int.
     Failed corner: the cell cannot be tested and is refined. Failed centre: not refined, reported.
     A cell is not refined if its halved width or height would be smaller than d_min.
  5. Refining a cell = measuring the 4 edge midpoints; a midpoint shared by two cells is measured once.

Every SE comes from the node itself (baseline sigma and T_int, see baseline.node_standard_error).
Node positions inside a cell use a doubled grid index (a, b): corners are (2i, 2j), the centre of cell
(ci, cj) is (2ci+1, 2cj+1) and the midpoints are the points with exactly one odd index. In the CSV
files i = a/2 and j = b/2, so a centre is e.g. i = 3.5, j = 4.5 (units of the coarse spacing).
"""
from __future__ import annotations

import csv
import itertools
import json
import math
import random
import statistics
from dataclasses import dataclass, field
from pathlib import Path

from measurement_settings import (REFINE_K, REFINE_DU_TOL_MS, REFINE_DU_INT_MS, SPOT_CHECK_FRACTION,
                                  N_MISS_MAX, D_MIN_MM)

# Columns of the refinement CSV and of the combined CSV; voltage_v stays the LAST column.
NODE_COLUMNS = ["timestamp", "stage", "cell", "i", "j", "x_mm", "z_mm", "speed_ms", "speed_std_ms",
                "n_readings", "span_s", "t_s", "n_eff", "se_ms", "se_target_met", "source", "status", "voltage_v"]
RAW_COLUMNS = ["stage", "i", "j", "k", "t_s", "speed_ms", "voltage_v"]
DECISION_COLUMNS = ["cell_i", "cell_j", "x0_mm", "x1_mm", "z0_mm", "z1_mm", "flagged", "flag_reason",
                    "max_pair_dU_ms", "spot_check", "centre_status", "centre_speed_ms", "centre_se_ms",
                    "predicted_ms", "r_ms", "se_res_ms", "k_se_res_ms", "dU_int_ms", "decision", "refined",
                    "blocked_by_d_min", "miss", "midpoints_ok", "midpoints_failed", "seed"]
COARSE_REQUIRED = ["i", "j", "x_mm", "z_mm", "speed_ms", "se_ms", "status", "voltage_v"]

# Settings of the coarse sweep that refinement reuses (stored next to the sweep CSV).
SWEEP_KEYS = ("nx", "nz", "x_start", "x_end", "z_start", "z_end", "settle_s", "samples_per_point", "feed_mm_min")


@dataclass(frozen=True)
class RefinementParams:
    k: float = REFINE_K
    du_tol_ms: float = REFINE_DU_TOL_MS
    du_int_ms: float = REFINE_DU_INT_MS
    spot_fraction: float = SPOT_CHECK_FRACTION
    n_miss_max: int = N_MISS_MAX
    d_min_mm: float = D_MIN_MM
    seed: int | None = None          # None = a fresh random seed for every round (it is saved in the files)

    def validate(self):
        if not self.k > 0:
            raise ValueError("k must be positive")
        if self.du_tol_ms < 0 or self.du_int_ms < 0:
            raise ValueError("dU_tol and dU_int must not be negative")
        if not 0 <= self.spot_fraction <= 1:
            raise ValueError("Spot-check fraction must be between 0 and 1")
        if self.n_miss_max < 0:
            raise ValueError("n_miss_max must not be negative")
        if self.d_min_mm < 0:
            raise ValueError("d_min must not be negative")
        if self.seed is not None and not 0 <= int(self.seed) < 2 ** 32:
            raise ValueError("Seed must be between 0 and 4294967295")


@dataclass(frozen=True)
class CoarseNode:
    i: int
    j: int
    x_mm: float
    z_mm: float
    speed_ms: float | None
    se_ms: float | None
    status: str

    @property
    def ok(self) -> bool:
        return self.status == "OK" and self.speed_ms is not None and self.se_ms is not None


@dataclass
class SweepData:
    """A finished coarse sweep as read back from its CSV (the CSV itself is never modified)."""
    path: Path
    nx: int
    nz: int
    xs: list
    zs: list
    nodes: dict
    rows: list            # the original CSV rows (strings), copied unchanged into the combined file
    baseline: dict        # content of <stem>_baseline.json
    settings: dict        # the sweep settings reused by the refinement: N, settle, feed, grid
    source: str

    @property
    def sigma_ms(self) -> float:
        return float(self.baseline["sigma_ms"])

    @property
    def t_int_s(self) -> float:
        return float(self.baseline["t_int_s"])


def _num(text):
    return None if text is None or str(text).strip() == "" else float(text)


def load_sweep(path) -> SweepData:
    """Read a coarse sweep CSV plus its baseline sidecar. Raises ValueError with a readable message."""
    path = Path(path)
    if not path.is_file():
        raise ValueError(f"Scan CSV not found: {path}")
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames or []
        rows = list(reader)
    if "stage" in fieldnames:
        raise ValueError("This is a refinement file. Choose the coarse sweep file (scan_*.csv).")
    missing = [c for c in COARSE_REQUIRED if c not in fieldnames]
    if missing:
        raise ValueError(f"Not a coarse sweep CSV (missing columns: {', '.join(missing)})")
    sidecar = path.with_name(path.stem + "_baseline.json")
    if not sidecar.is_file():
        raise ValueError("Run a baseline first: this sweep has no baseline summary "
                         f"({sidecar.name}), so the standard errors are unknown. Run a baseline, repeat the coarse "
                         "sweep and refine that sweep.")
    try:
        meta = json.loads(sidecar.read_text(encoding="utf-8"))
        float(meta["sigma_ms"]); float(meta["t_int_s"])
    except (ValueError, KeyError, TypeError) as exc:
        raise ValueError(f"Baseline summary {sidecar.name} is unreadable: {exc}")
    settings = meta.get("sweep")
    if not isinstance(settings, dict) or any(key not in settings for key in SWEEP_KEYS):
        raise ValueError(f"{sidecar.name} has no sweep settings (it was made by an older version). "
                         "Repeat the coarse sweep with this version, then refine.")
    nx, nz = int(settings["nx"]), int(settings["nz"])
    nodes, xs, zs = {}, {}, {}
    for row in rows:
        try:
            i, j = int(row["i"]), int(row["j"])
        except ValueError:
            raise ValueError("This is not a coarse sweep CSV (node indices are not whole numbers).")
        if (i, j) in nodes:
            raise ValueError(f"Node ({i}, {j}) appears twice in {path.name}")
        speed, se = _num(row["speed_ms"]), _num(row["se_ms"])
        status = row["status"]
        if status == "OK" and (speed is None or se is None):
            raise ValueError(f"Node ({i}, {j}) has no standard error; the sweep was recorded without a baseline. "
                             "Run a baseline first, repeat the coarse sweep and refine that sweep.")
        x, z = float(row["x_mm"]), float(row["z_mm"])
        nodes[(i, j)] = CoarseNode(i, j, x, z, speed if status == "OK" else None, se if status == "OK" else None, status)
        xs.setdefault(i, x); zs.setdefault(j, z)
    if len(nodes) != nx * nz or sorted(xs) != list(range(nx)) or sorted(zs) != list(range(nz)):
        raise ValueError(f"The sweep is incomplete: {len(nodes)} of {nx * nz} nodes in {path.name}. "
                         "Only a finished sweep can be refined.")
    source = rows[0]["source"] if rows and "source" in rows[0] else str(meta.get("source", ""))
    return SweepData(path, nx, nz, [xs[i] for i in range(nx)], [zs[j] for j in range(nz)], nodes, rows,
                     meta, {key: settings[key] for key in SWEEP_KEYS}, source)


# ----------------------------------------------------------------------------------------- the tests

def corner_test(corners, params: RefinementParams):
    """-> (flagged, reason, max |dU| over the pairs of valid corners). reason: 'PAIR', 'FAILED_CORNER' or ''."""
    valid = [c for c in corners if c.ok]
    max_du = 0.0 if len(valid) >= 2 else None
    pair_hit = False
    for a, b in itertools.combinations(valid, 2):
        du = abs(a.speed_ms - b.speed_ms)
        max_du = max(max_du, du)
        if du > params.k * math.hypot(a.se_ms, b.se_ms) and du > params.du_tol_ms:
            pair_hit = True
    if len(valid) < len(corners):
        return True, "FAILED_CORNER", max_du
    return pair_hit, ("PAIR" if pair_hit else ""), max_du


def centre_residual(corners, centre_speed, centre_se):
    """-> (predicted centre value, r, SE_res) for four valid corners and a measured centre."""
    pred = sum(c.speed_ms for c in corners) / 4.0
    se_res = math.sqrt(centre_se ** 2 + sum((0.25 * c.se_ms) ** 2 for c in corners))
    return pred, centre_speed - pred, se_res


def select_spot_checks(unflagged, fraction, rng: random.Random):
    """max(1, round-half-up(fraction * n)) cells, uniform without repeats; deterministic for a given seed."""
    cells = sorted(unflagged)
    if not cells:
        return []
    n_spot = min(len(cells), max(1, int(math.floor(fraction * len(cells) + 0.5))))
    return sorted(rng.sample(cells, n_spot))


# ------------------------------------------------------------------------------------- cells and plans

@dataclass
class CellInfo:
    cell: tuple
    x0: float
    x1: float
    z0: float
    z1: float
    flagged: bool = False
    reason: str = ""
    max_pair_du: float | None = None
    failed_corner: bool = False
    spot: bool = False
    centre_status: str = "NOT_VISITED"      # OK / SENSOR_FAILED / NOT_VISITED
    centre_speed: float | None = None
    centre_se: float | None = None
    predicted: float | None = None
    r: float | None = None
    se_res: float | None = None
    k_se_res: float | None = None
    decision: str = "NOT_VISITED"           # LINEAR / REFINE / UNTESTABLE / CENTRE_FAILED / NOT_VISITED
    refined: bool = False
    blocked: bool = False                   # wanted refinement, but the halved spacing is below d_min
    miss: bool = False
    midpoints_ok: int = 0
    midpoints_failed: int = 0

    @property
    def width(self):
        return self.x1 - self.x0

    @property
    def height(self):
        return self.z1 - self.z0


@dataclass
class Target:
    """A node to visit. (a, b) is the doubled grid index; cells lists the cells that asked for it."""
    stage: str          # centre / spot_centre / midpoint
    a: int
    b: int
    x_mm: float
    z_mm: float
    cells: list = field(default_factory=list)

    @property
    def i(self):
        return self.a / 2

    @property
    def j(self):
        return self.b / 2

    @property
    def cell_label(self):
        return ";".join(f"{ci}:{cj}" for ci, cj in self.cells)


@dataclass
class Analysis:
    params: RefinementParams
    seed: int
    sweep: SweepData
    cells: dict         # (ci, cj) -> CellInfo

    @property
    def flagged(self):
        return sorted(c for c, info in self.cells.items() if info.flagged)

    @property
    def spot(self):
        return sorted(c for c, info in self.cells.items() if info.spot)


def corners_of(sweep: SweepData, cell):
    ci, cj = cell
    return [sweep.nodes[(ci, cj)], sweep.nodes[(ci + 1, cj)], sweep.nodes[(ci, cj + 1)], sweep.nodes[(ci + 1, cj + 1)]]


def analyse(sweep: SweepData, params: RefinementParams) -> Analysis:
    """Corner test on every cell, then the spot-check draw. No movement is needed for this."""
    params.validate()
    seed = int(params.seed) if params.seed is not None else random.SystemRandom().randrange(2 ** 32)
    cells = {}
    for cj in range(sweep.nz - 1):
        for ci in range(sweep.nx - 1):
            info = CellInfo((ci, cj), sweep.xs[ci], sweep.xs[ci + 1], sweep.zs[cj], sweep.zs[cj + 1])
            info.flagged, info.reason, info.max_pair_du = corner_test(corners_of(sweep, (ci, cj)), params)
            info.failed_corner = info.reason == "FAILED_CORNER"
            cells[(ci, cj)] = info
    unflagged = [c for c, info in cells.items() if not info.flagged]
    for c in select_spot_checks(unflagged, params.spot_fraction, random.Random(seed)):
        cells[c].spot = True
    return Analysis(params, seed, sweep, cells)


def _coordinate(values, a):
    """Position for a doubled index: even = a grid line, odd = halfway between two grid lines."""
    return values[a // 2] if a % 2 == 0 else (values[a // 2] + values[a // 2 + 1]) / 2.0


def make_target(sweep: SweepData, stage, a, b, cells) -> Target:
    return Target(stage, a, b, _coordinate(sweep.xs, a), _coordinate(sweep.zs, b), list(cells))


def centre_targets(analysis: Analysis):
    """Centres of all flagged cells and of the spot-check cells (unordered; see nearest_neighbour_order)."""
    out = []
    for (ci, cj), info in sorted(analysis.cells.items()):
        if info.flagged or info.spot:
            out.append(make_target(analysis.sweep, "spot_centre" if info.spot else "centre", 2 * ci + 1, 2 * cj + 1, [(ci, cj)]))
    return out


def evaluate_cell(analysis: Analysis, cell, centre_speed, centre_se):
    """Centre test for one visited cell (centre_speed None = the centre node failed). Updates and returns the CellInfo."""
    params, info = analysis.params, analysis.cells[cell]
    corners = corners_of(analysis.sweep, cell)
    info.centre_speed, info.centre_se = centre_speed, centre_se
    info.centre_status = "OK" if centre_speed is not None else "SENSOR_FAILED"
    refine = False
    if centre_speed is None:
        info.decision = "CENTRE_FAILED"          # reported, never refined
    elif info.failed_corner:
        info.decision, refine = "UNTESTABLE", True   # no complete prediction: refine instead of guessing
    else:
        info.predicted, info.r, info.se_res = centre_residual(corners, centre_speed, centre_se)
        info.k_se_res = params.k * info.se_res
        refine = abs(info.r) > info.k_se_res and abs(info.r) > params.du_int_ms
        info.decision = "REFINE" if refine else "LINEAR"
    too_fine = min(info.width, info.height) / 2.0 < params.d_min_mm
    info.refined = refine and not too_fine
    info.blocked = refine and too_fine
    info.miss = info.spot and info.decision == "REFINE"
    return info


def midpoint_targets(sweep: SweepData, cells):
    """The 4 edge midpoints of every given cell; a midpoint shared by two cells appears once."""
    found = {}
    for ci, cj in sorted(cells):
        for a, b in ((2 * ci + 1, 2 * cj), (2 * ci + 1, 2 * cj + 2), (2 * ci, 2 * cj + 1), (2 * ci + 2, 2 * cj + 1)):
            if (a, b) in found:
                found[(a, b)].cells.append((ci, cj))
            else:
                found[(a, b)] = make_target(sweep, "midpoint", a, b, [(ci, cj)])
    return [found[key] for key in sorted(found)]


def nearest_neighbour_order(start_xz, targets):
    """Greedy path: always go to the closest unvisited target next. The whole path is fixed before any
    movement (ties are broken by z, then x, so the result is reproducible)."""
    remaining, order, pos = list(targets), [], tuple(start_xz)
    while remaining:
        nxt = min(remaining, key=lambda t: (math.hypot(t.x_mm - pos[0], t.z_mm - pos[1]), t.z_mm, t.x_mm))
        remaining.remove(nxt)
        order.append(nxt)
        pos = (nxt.x_mm, nxt.z_mm)
    return order


def threshold_warnings(sweep: SweepData, params: RefinementParams):
    """Warn if dU_tol / dU_int are below what the noise of the nodes can resolve (typical node SE)."""
    ses = [n.se_ms for n in sweep.nodes.values() if n.ok]
    if not ses:
        return []
    se = statistics.median(ses)
    out = []
    min_tol, min_int = params.k * math.sqrt(2.0) * se, params.k * math.sqrt(1.25) * se
    if params.du_tol_ms < min_tol:
        out.append(f"dU_tol = {params.du_tol_ms:g} m/s is below k*sqrt(2)*SE = {min_tol:.3f} m/s (median node SE "
                   f"{se:.3f} m/s): the corner test will flag cells by chance.")
    if params.du_int_ms < min_int:
        out.append(f"dU_int = {params.du_int_ms:g} m/s is below k*SE_res = {min_int:.3f} m/s (median node SE "
                   f"{se:.3f} m/s): the centre test cannot resolve deviations that small.")
    return out


# ------------------------------------------------------------------------------------------- reporting

def summarise(analysis: Analysis) -> dict:
    cells = analysis.cells
    spot = [i for i in cells.values() if i.spot]
    misses = sum(1 for i in spot if i.miss)
    return {
        "seed": analysis.seed,
        "n_cells": len(cells),
        "n_flagged": sum(1 for i in cells.values() if i.flagged),
        "n_flagged_failed_corner": sum(1 for i in cells.values() if i.failed_corner),
        "n_spot_checks": len(spot),
        "spot_check_cells": [list(i.cell) for i in spot],
        "n_spot_misses": misses,
        "n_miss_max": analysis.params.n_miss_max,
        "grid_too_coarse": misses > analysis.params.n_miss_max,
        "n_centres_visited": sum(1 for i in cells.values() if i.centre_status != "NOT_VISITED"),
        "centres_failed": [list(i.cell) for i in cells.values() if i.decision == "CENTRE_FAILED"],
        "n_refined": sum(1 for i in cells.values() if i.refined),
        "refined_cells": [list(i.cell) for i in cells.values() if i.refined],
        "blocked_by_d_min": [list(i.cell) for i in cells.values() if i.blocked],
    }


def write_decisions_csv(path, analysis: Analysis):
    with Path(path).open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(DECISION_COLUMNS)
        for (ci, cj), i in sorted(analysis.cells.items(), key=lambda kv: (kv[0][1], kv[0][0])):
            w.writerow([ci, cj, i.x0, i.x1, i.z0, i.z1, i.flagged, i.reason, _fmt(i.max_pair_du), i.spot,
                        i.centre_status, _fmt(i.centre_speed), _fmt(i.centre_se), _fmt(i.predicted), _fmt(i.r),
                        _fmt(i.se_res), _fmt(i.k_se_res), analysis.params.du_int_ms, i.decision, i.refined,
                        i.blocked, i.miss, i.midpoints_ok, i.midpoints_failed, analysis.seed])


def write_combined_csv(path, sweep: SweepData, refinement_rows):
    """ALL data in one file: the coarse rows exactly as recorded, then the refinement rows.
    The original coarse CSV is only read, never changed."""
    with Path(path).open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=NODE_COLUMNS, extrasaction="ignore")
        w.writeheader()
        for row in sweep.rows:
            w.writerow({**row, "stage": "coarse", "cell": ""})
        for row in refinement_rows:
            w.writerow(row)


def _fmt(value):
    return "" if value is None else value
