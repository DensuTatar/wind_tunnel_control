"""Refinement round 1: the decision logic with hand-made numbers, and full simulated rounds with a narrow wake."""
import csv
import hashlib
import json
import math
import random
import tempfile
import threading
import unittest
from pathlib import Path

from backend.contracts import Measurement, Position, ScanPlan, SensorTimeout
from backend.controller import WindTunnelController
from backend.measurement import refinement as ref
from backend.measurement.fs7 import speed_to_voltage, voltage_to_speed
from backend.simulators import SimulatedMotion


# --------------------------------------------------------------------------------- hand-made sweeps

def make_sweep(nx=5, nz=4, field=lambda x, z: 10.0, se=0.05, pitch=20.0, failed=(), path="x.csv"):
    xs, zs = [pitch * i for i in range(nx)], [pitch * j for j in range(nz)]
    nodes, rows = {}, []
    for j in range(nz):
        for i in range(nx):
            bad = (i, j) in failed
            nodes[(i, j)] = ref.CoarseNode(i, j, xs[i], zs[j], None if bad else field(xs[i], zs[j]),
                                           None if bad else se, "SENSOR_FAILED" if bad else "OK")
            rows.append({"i": str(i), "j": str(j), "x_mm": str(xs[i]), "z_mm": str(zs[j])})
    return ref.SweepData(Path(path), nx, nz, xs, zs, nodes, rows, {"sigma_ms": 0.1, "t_int_s": 0.001},
                         {"nx": nx, "nz": nz, "settle_s": 0.0, "samples_per_point": 3, "feed_mm_min": 1200}, "SIMULATION")


def corners(values, se=0.1):
    return [ref.CoarseNode(0, 0, 0, 0, v, se, "OK") for v in values]


P = ref.RefinementParams


class CornerTestTests(unittest.TestCase):
    def test_flat_field_is_not_flagged(self):
        self.assertEqual(ref.corner_test(corners([10, 10, 10, 10]), P())[:2], (False, ""))

    def test_needs_both_significance_and_tolerance(self):
        # k * hypot(0.05, 0.05) = 0.141 and dU_tol = 0.3: 0.2 passes the first condition only, 0.4 passes both
        c = lambda a, b: corners([a, b, a, a], se=0.05)
        self.assertFalse(ref.corner_test(c(10.0, 10.2), P())[0])
        self.assertTrue(ref.corner_test(c(10.0, 10.4), P())[0])
        # noisy nodes: k * hypot(0.3, 0.3) = 0.85, a 0.4 difference is not significant
        self.assertFalse(ref.corner_test(corners([10.0, 10.4, 10.0, 10.0], se=0.3), P())[0])

    def test_all_six_pairs_are_used(self):
        # only the diagonal pair (corner 0 vs corner 3) differs
        flagged, reason, max_du = ref.corner_test(corners([10.0, 10.2, 10.2, 11.0], se=0.05), P())
        self.assertTrue(flagged); self.assertEqual(reason, "PAIR"); self.assertAlmostEqual(max_du, 1.0)

    def test_failed_corner_flags_the_cell(self):
        cs = corners([10, 10, 10, 10]); cs[2] = ref.CoarseNode(0, 0, 0, 0, None, None, "SENSOR_FAILED")
        self.assertEqual(ref.corner_test(cs, P())[:2], (True, "FAILED_CORNER"))


class CentreTestTests(unittest.TestCase):
    def evaluate(self, centre, se_c=0.1, field=lambda x, z: 10.0, **kw):
        sweep = make_sweep(se=0.1, field=field, **kw)
        a = ref.analyse(sweep, P(seed=1))
        info = ref.evaluate_cell(a, (0, 0), centre, se_c)
        return info

    def test_se_res_matches_the_formula(self):
        info = self.evaluate(10.5)
        self.assertAlmostEqual(info.se_res, math.sqrt(0.1 ** 2 + 4 * (0.25 * 0.1) ** 2))   # 0.1118
        self.assertAlmostEqual(info.predicted, 10.0); self.assertAlmostEqual(info.r, 0.5)

    def test_both_conditions_are_needed(self):
        self.assertEqual(self.evaluate(10.5).decision, "REFINE")       # 0.5 > 2*0.1118 and > 0.3
        self.assertEqual(self.evaluate(10.25).decision, "LINEAR")      # 0.25 > 0.2236 but not > dU_int = 0.3
        self.assertEqual(self.evaluate(10.2).decision, "LINEAR")       # not significant
        self.assertEqual(self.evaluate(9.5).decision, "REFINE")        # negative residual counts the same

    def test_linear_gradient_needs_no_refinement(self):
        info = self.evaluate(10.0 + 0.5 * (10 + 10) / 20.0, field=lambda x, z: 10.0 + 0.5 * x / 20.0 + 0.2 * z / 20.0)
        # centre of a linear field = mean of the corners, so r is zero whatever the gradient
        self.assertEqual(info.decision, "LINEAR")

    def test_failed_corner_is_untestable_and_refined(self):
        info = self.evaluate(10.0, failed=[(1, 1)])
        self.assertEqual(info.decision, "UNTESTABLE"); self.assertTrue(info.refined)

    def test_failed_centre_is_reported_not_refined(self):
        info = self.evaluate(None, se_c=None)
        self.assertEqual((info.decision, info.refined, info.centre_status), ("CENTRE_FAILED", False, "SENSOR_FAILED"))

    def test_d_min_blocks_refinement(self):
        info = self.evaluate(10.5, pitch=10.0)         # halved spacing 5 mm < 6 mm
        self.assertEqual(info.decision, "REFINE"); self.assertFalse(info.refined); self.assertTrue(info.blocked)
        self.assertTrue(self.evaluate(10.5, pitch=12.0).refined)       # 6 mm is allowed


class SpotCheckTests(unittest.TestCase):
    def test_count_is_max_1_round_half_up(self):
        cells = [(i, 0) for i in range(100)]
        self.assertEqual(len(ref.select_spot_checks(cells, 0.03, random.Random(1))), 3)
        self.assertEqual(len(ref.select_spot_checks(cells[:10], 0.03, random.Random(1))), 1)     # 0.3 -> at least one
        self.assertEqual(len(ref.select_spot_checks(cells[:50], 0.03, random.Random(1))), 2)     # 1.5 -> 2 (half up)
        self.assertEqual(len(ref.select_spot_checks(cells[:2], 1.0, random.Random(1))), 2)
        self.assertEqual(ref.select_spot_checks([], 0.03, random.Random(1)), [])

    def test_same_seed_same_cells_and_different_seed_differs(self):
        cells = [(i, j) for i in range(13) for j in range(12)]
        a = ref.select_spot_checks(cells, 0.1, random.Random(7))
        self.assertEqual(a, ref.select_spot_checks(list(reversed(cells)), 0.1, random.Random(7)))   # input order does not matter
        self.assertNotEqual(a, ref.select_spot_checks(cells, 0.1, random.Random(8)))
        self.assertEqual(len(set(a)), len(a))

    def test_analyse_uses_unflagged_cells_only_and_saves_the_seed(self):
        sweep = make_sweep(field=lambda x, z: 10.0 + (3.0 if x >= 40 else 0.0))     # step between x = 20 and 40
        a = ref.analyse(sweep, P(seed=5, spot_fraction=1.0))
        flagged = set(a.flagged)
        self.assertEqual(flagged, {(1, 0), (1, 1), (1, 2)}); self.assertTrue(set(a.spot).isdisjoint(flagged))
        self.assertEqual(len(a.spot) + len(flagged), len(a.cells)); self.assertEqual(a.seed, 5)
        fresh = {ref.analyse(sweep, P()).seed for _ in range(5)}
        self.assertGreater(len(fresh), 1); self.assertTrue(all(0 <= s < 2 ** 32 for s in fresh))


class GeometryTests(unittest.TestCase):
    def test_shared_midpoints_are_measured_once(self):
        sweep = make_sweep()
        t = ref.midpoint_targets(sweep, [(0, 0), (1, 0)])
        self.assertEqual(len(t), 7)                                   # 4 + 4 - 1 shared
        shared = [x for x in t if (x.a, x.b) == (2, 1)][0]
        self.assertEqual(shared.cells, [(0, 0), (1, 0)]); self.assertEqual((shared.x_mm, shared.z_mm), (20.0, 10.0))
        self.assertTrue(all(x.stage == "midpoint" for x in t))
        self.assertTrue(all((x.a % 2) + (x.b % 2) == 1 for x in t))   # exactly one odd index = an edge midpoint

    def test_centre_position_and_labels(self):
        sweep = make_sweep()
        c = ref.make_target(sweep, "centre", 3, 5, [(1, 2)])
        self.assertEqual((c.x_mm, c.z_mm, c.i, c.j, c.cell_label), (30.0, 50.0, 1.5, 2.5, "1:2"))

    def test_nearest_neighbour_is_greedy_and_reproducible(self):
        sweep = make_sweep(nx=8, nz=2)
        ts = [ref.make_target(sweep, "centre", 2 * c + 1, 1, [(c, 0)]) for c in (5, 1, 3, 0, 6)]
        order = ref.nearest_neighbour_order((0.0, 0.0), ts)
        self.assertEqual([t.cells[0][0] for t in order], [0, 1, 3, 5, 6])
        self.assertEqual([t.cells[0][0] for t in ref.nearest_neighbour_order((0.0, 0.0), list(reversed(ts)))], [0, 1, 3, 5, 6])

    def test_warns_when_tolerances_are_below_the_noise(self):
        sweep = make_sweep(se=0.1)         # k*sqrt(2)*SE = 0.283, k*sqrt(1.25)*SE = 0.224
        self.assertEqual(ref.threshold_warnings(sweep, P()), [])
        self.assertEqual(len(ref.threshold_warnings(sweep, P(du_tol_ms=0.1, du_int_ms=0.1))), 2)

    def test_parameter_validation(self):
        for bad in (P(k=0), P(du_tol_ms=-1), P(spot_fraction=1.5), P(n_miss_max=-1), P(d_min_mm=-1), P(seed=-3)):
            with self.assertRaises(ValueError): bad.validate()
        P(seed=0).validate()


# ------------------------------------------------------------------------------ simulated full rounds

class FastMotion(SimulatedMotion):
    """The simulated motion without its artificial delays, so a whole round takes a fraction of a second."""
    def home(self, cancelled):
        self._check_cancel(cancelled); self.position = Position(0.0, 0.0); self.homed = True; self.state = "Idle"
        return self.position

    def move_to(self, position, feed, cancelled):
        self._check_cancel(cancelled); self.position = position; return self.position


class WakeSensor:
    """Speed field with a narrow wake at x = 50 mm (between nodes 40 and 60) and a tiny deterministic noise."""
    def __init__(self, motion, fail_at=(), on_sample=None):
        self.motion, self.fail_at, self.n, self.on_sample = motion, set(fail_at), 0, on_sample

    def connect(self): pass
    def disconnect(self): pass

    def sample(self):
        self.n += 1
        if self.on_sample: self.on_sample(self.n)
        p = self.motion.position
        if (round(p.x_mm, 3), round(p.z_mm, 3)) in self.fail_at:
            raise SensorTimeout("no reply")
        v = 10.0 + 0.01 * p.x_mm - 6.0 * math.exp(-((p.x_mm - 50.0) / 12.0) ** 2) + 0.05 * math.sin(0.9 * self.n)
        v = max(v, 2.1)
        return Measurement(v, None, None, voltage_v=speed_to_voltage(v))


PLAN = ScanPlan(0, 100, 0, 80, 6, 5, 0.0, 3, 1200)     # 6 x 5 nodes, pitch 20 x 20 mm -> 5 x 4 = 20 cells


def rows(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class RoundTests(unittest.TestCase):
    def make(self, **sensor_kw):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.events = []
        c = WindTunnelController(lambda kind, data: self.events.append((kind, data)), output_dir=self.tmp.name)
        c.connect("Simulation")
        c.motion = FastMotion(); c.motion.connect(); c.motion.home(c.cancel)
        c.sensor = WakeSensor(c.motion, **sensor_kw); c.homed = True
        self.addCleanup(lambda: setattr(c, "motion", None))
        return c

    def baseline_and_sweep(self, c, plan=PLAN):
        c.run_baseline(0.3)
        c.run_scan(plan)
        return c.last_sweep_path

    def kinds(self, name):
        return [d for k, d in self.events if k == name]

    def test_full_round_files_and_decisions(self):
        c = self.make()
        sweep_csv = self.baseline_and_sweep(c)
        before = sha(sweep_csv)
        sweep = c.prepare_refinement()
        params = P(seed=11, spot_fraction=1.0)          # check every unflagged cell: the hidden wake must be found
        c.run_refinement(sweep, params)
        self.assertEqual(sha(sweep_csv), before)                     # the original coarse file is untouched
        fin = self.kinds("refinement_finished")[0]
        self.assertTrue(fin["completed"])
        new, comb, dec = rows(fin["path"]), rows(fin["combined_path"]), rows(fin["decisions_path"])
        report = json.loads(Path(fin["report_path"]).read_text())
        raw = rows(Path(fin["path"]).parent / "raw" / (Path(fin["path"]).stem + "_raw.csv"))
        # columns: voltage_v last everywhere, same N as the sweep, nodes only at half steps
        for path in (fin["path"], fin["combined_path"]):
            with open(path) as f:
                self.assertEqual(f.readline().strip().split(",")[-1], "voltage_v")
        self.assertEqual(list(raw[0])[-1], "voltage_v")
        self.assertTrue(all(r["n_readings"] == "3" for r in new if r["status"] == "OK"))
        self.assertTrue(all(float(r["i"]) % 1 or float(r["j"]) % 1 for r in new))      # never a coarse node position
        for r in new:
            self.assertAlmostEqual(voltage_to_speed(float(r["voltage_v"])), float(r["speed_ms"]), delta=0.1)
        # combined = all coarse rows unchanged + all new rows
        original = rows(sweep_csv)
        self.assertEqual(len(comb), len(original) + len(new))
        self.assertEqual([r["stage"] for r in comb[:len(original)]], ["coarse"] * len(original))
        for a, b in zip(original, comb):
            for key in ("i", "j", "x_mm", "z_mm", "speed_ms", "se_ms", "status", "voltage_v", "timestamp"):
                self.assertEqual(a[key], b[key])
        # decisions: every cell, the wake cells found by spot checks, refined cells got all 4 midpoints
        self.assertEqual(len(dec), 20)
        wake = [d for d in dec if d["cell_i"] in ("2",)]              # cells between x = 40 and 60
        self.assertTrue(all(d["decision"] == "REFINE" for d in wake))
        self.assertTrue(report["summary"]["grid_too_coarse"])        # the wake cells were not flagged by the corners: spot misses > 1
        self.assertGreater(report["summary"]["n_spot_misses"], params.n_miss_max)
        self.assertTrue(all(d["seed"] == "11" for d in dec)); self.assertEqual(report["parameters"]["seed"], 11)
        midpoints = [r for r in new if r["stage"] == "midpoint"]
        keys = [(r["i"], r["j"]) for r in midpoints]
        self.assertEqual(len(keys), len(set(keys)))                  # shared midpoints measured once
        refined = [d for d in dec if d["refined"] == "True"]
        self.assertTrue(all(int(d["midpoints_ok"]) == 4 for d in refined))
        # no movement-plan surprises: visited in the planned nearest-neighbour order, centres first
        stages = [r["stage"] for r in new]
        self.assertEqual(stages, sorted(stages, key=lambda s: s == "midpoint"))
        a = ref.analyse(sweep, params)
        planned = ref.nearest_neighbour_order((0.0, 0.0), ref.centre_targets(a))
        self.assertEqual([(float(r["i"]), float(r["j"])) for r in new if r["stage"] != "midpoint"],
                         [(t.i, t.j) for t in planned])

    def test_defaults_follow_the_agreed_values(self):
        p = P()
        self.assertEqual((p.k, p.du_tol_ms, p.du_int_ms, p.spot_fraction, p.n_miss_max, p.d_min_mm, p.seed),
                         (2.0, 0.3, 0.3, 0.03, 1, 6.0, None))

    def test_gates_before_any_movement(self):
        c = self.make()
        with self.assertRaisesRegex(RuntimeError, "Run a baseline first"):
            c.prepare_refinement()
        c.run_baseline(0.3)
        with self.assertRaisesRegex(RuntimeError, "Run a coarse sweep first"):
            c.prepare_refinement()
        # a sweep recorded without any baseline can't be refined either
        c2 = self.make(); c2.run_scan(PLAN); c2.baseline = (c.baseline[0], c.baseline[1])
        with self.assertRaisesRegex(ValueError, "Run a baseline first"):
            c2.prepare_refinement()

    def test_settings_come_from_the_sweep_and_older_sweeps_can_be_loaded(self):
        c = self.make()
        plan = ScanPlan(0, 100, 0, 80, 6, 5, 0.0, 4, 900)
        path = self.baseline_and_sweep(c, plan)
        sweep = c.prepare_refinement(str(path))              # explicit "load scan CSV" path
        self.assertEqual((sweep.settings["samples_per_point"], sweep.settings["feed_mm_min"], sweep.nx, sweep.nz), (4, 900, 6, 5))
        c.run_refinement(sweep, P(seed=3))
        new = rows(self.kinds("refinement_finished")[0]["path"])
        self.assertTrue(all(r["n_readings"] == "4" for r in new if r["status"] == "OK"))   # N of the sweep, not the default 5

    def test_refinement_and_combined_files_are_refused_as_input(self):
        c = self.make()
        self.baseline_and_sweep(c)
        c.run_refinement(c.prepare_refinement(), P(seed=1))
        fin = self.kinds("refinement_finished")[0]
        with self.assertRaisesRegex(ValueError, "refinement file"):
            ref.load_sweep(fin["combined_path"])

    def test_failed_corner_is_flagged_untestable_and_never_remeasured(self):
        c = self.make(fail_at=[(40.0, 40.0)])                # coarse node (2, 2) fails
        self.baseline_and_sweep(c)
        failed_rows = [r for r in rows(c.last_sweep_path) if r["status"] == "SENSOR_FAILED"]
        self.assertEqual(len(failed_rows), 1); self.assertEqual(failed_rows[0]["voltage_v"], "")
        c.sensor.fail_at = set()                             # the sensor works again during the refinement
        c.run_refinement(c.prepare_refinement(), P(seed=2, spot_fraction=0.0))
        fin = self.kinds("refinement_finished")[0]
        dec = {(d["cell_i"], d["cell_j"]): d for d in rows(fin["decisions_path"])}
        around = [dec[k] for k in (("1", "1"), ("2", "1"), ("1", "2"), ("2", "2"))]
        self.assertTrue(all(d["flag_reason"] == "FAILED_CORNER" and d["decision"] == "UNTESTABLE" and d["refined"] == "True" for d in around))
        new = rows(fin["path"])
        self.assertFalse(any((r["i"], r["j"]) == ("2", "2") for r in new))        # the failed node itself is not measured again

    def test_failed_centre_and_midpoint_are_flagged_and_listed_not_refined(self):
        c = self.make()
        self.baseline_and_sweep(c)
        sweep = c.prepare_refinement()
        a = ref.analyse(sweep, P(seed=4, spot_fraction=1.0))
        target = ref.centre_targets(a)[0]
        c.sensor.fail_at = {(round(target.x_mm, 3), round(target.z_mm, 3))}
        c.run_refinement(sweep, P(seed=4, spot_fraction=1.0))
        fin = self.kinds("refinement_finished")[0]
        self.assertEqual(len(fin["failed"]), 1); self.assertEqual(fin["failed"][0]["stage"], target.stage)
        dec = {(d["cell_i"], d["cell_j"]): d for d in rows(fin["decisions_path"])}
        d = dec[(str(target.cells[0][0]), str(target.cells[0][1]))]
        self.assertEqual((d["decision"], d["refined"], d["centre_status"]), ("CENTRE_FAILED", "False", "SENSOR_FAILED"))
        failed_rows = [r for r in rows(fin["path"]) if r["status"] == "SENSOR_FAILED"]
        self.assertEqual(failed_rows[0]["voltage_v"], "")
        self.assertEqual(len(self.kinds("node_failed")), 1)

    def test_stop_midway_still_writes_files_with_what_was_measured(self):
        c = self.make()
        self.baseline_and_sweep(c)
        sweep = c.prepare_refinement()
        count = c.sensor.n
        c.sensor.on_sample = lambda n: c.cancel.set() if n == count + 3 * 4 + 1 else None     # during the 5th node
        with self.assertRaises(InterruptedError):
            c.run_refinement(sweep, P(seed=9))
        self.assertFalse(c.homed)
        fin = self.kinds("refinement_finished")[0]
        self.assertFalse(fin["completed"])
        self.assertEqual(len(rows(fin["path"])), 4)
        self.assertEqual(len(rows(fin["combined_path"])), 30 + 4)
        self.assertEqual(len(rows(fin["decisions_path"])), 20)

    def test_wrong_source_is_refused(self):
        c = self.make()
        path = self.baseline_and_sweep(c)
        c.source = "REAL"
        with self.assertRaisesRegex(RuntimeError, "recorded with source SIMULATION"):
            c.prepare_refinement(path)

    def test_probe_homes_once_and_nodes_stay_inside_the_travel(self):
        c = self.make()
        self.baseline_and_sweep(c)
        homes = []
        original = c.motion.home
        c.motion.home = lambda cancel: (homes.append(1), original(cancel))[1]
        c.run_refinement(c.prepare_refinement(), P(seed=6, spot_fraction=1.0))
        self.assertEqual(len(homes), 1)
        for r in rows(self.kinds("refinement_finished")[0]["path"]):
            self.assertTrue(0 <= float(r["x_mm"]) <= 100 and 0 <= float(r["z_mm"]) <= 80)


if __name__ == "__main__":
    unittest.main()
