import csv
import statistics
import tempfile
import threading
import unittest
from pathlib import Path
from backend.contracts import Measurement, MachineLimits, Position
from backend.controller import WindTunnelController
from backend.measurement import GridSpec, sample_node


class FakeClock:
    def __init__(self): self.now = 100.0
    def __call__(self): return self.now
    def sleep(self, s): self.now += s


class FakeSensor:
    """Returns scripted speeds; every call to sample() costs `cost` seconds on the fake clock."""
    def __init__(self, speeds, clock, cost=0.01, pressure=None):
        self.speeds, self.clock, self.cost, self.pressure, self.calls = list(speeds), clock, cost, pressure, 0
    def sample(self):
        self.clock.now += self.cost
        v = self.speeds[self.calls % len(self.speeds)]; self.calls += 1
        return Measurement(v, self.pressure, None)


class SamplingTests(unittest.TestCase):
    def test_statistics_and_times(self):
        c = FakeClock(); s = FakeSensor([1, 2, 3, 4, 5], c, pressure=100.0)
        node = sample_node(s, 5, clock=c, sleep=c.sleep)
        self.assertEqual(node.n, 5)
        self.assertEqual(node.speeds_ms, (1, 2, 3, 4, 5))
        self.assertAlmostEqual(node.mean_speed_ms, 3.0)
        self.assertAlmostEqual(node.std_speed_ms, statistics.stdev([1, 2, 3, 4, 5]))   # n-1 definition
        self.assertAlmostEqual(node.span_s, 0.04)
        self.assertAlmostEqual(node.t_mid_s, 100.03)           # middle of first (100.01) and last (100.05)
        self.assertEqual(node.mean_pressure_pa, 100.0); self.assertIsNone(node.mean_temperature_c)
        self.assertTrue(node.timestamp.endswith("+00:00"))
        self.assertEqual(node.summary().speed_ms, 3.0)
        self.assertEqual(node.summary().timestamp, node.timestamp)

    def test_single_reading_has_no_std(self):
        c = FakeClock(); node = sample_node(FakeSensor([2.5], c), 1, clock=c, sleep=c.sleep)
        self.assertEqual(node.mean_speed_ms, 2.5); self.assertIsNone(node.std_speed_ms); self.assertEqual(node.span_s, 0)

    def test_interval_pacing(self):
        c = FakeClock(); node = sample_node(FakeSensor([1], c, cost=0.001), 4, interval_s=0.1, clock=c, sleep=c.sleep)
        gaps = [b - a for a, b in zip(node.times_s, node.times_s[1:])]
        for g in gaps: self.assertAlmostEqual(g, 0.1, delta=0.005)

    def test_cancel_raises_and_returns_nothing(self):
        c = FakeClock(); ev = threading.Event(); s = FakeSensor([1], c)
        orig = s.sample
        def sample():
            r = orig()
            if s.calls == 2: ev.set()
            return r
        s.sample = sample
        with self.assertRaises(InterruptedError): sample_node(s, 5, ev, clock=c, sleep=c.sleep)
        self.assertEqual(s.calls, 2)    # stopped before a third reading was requested

    def test_minimum_span(self):
        c = FakeClock(); node = sample_node(FakeSensor([1], c), 5, clock=c, sleep=c.sleep, min_span_s=0.1)
        self.assertGreaterEqual(node.n, 5)
        self.assertGreaterEqual(node.span_s, 0.1)

    def test_invalid_input(self):
        c = FakeClock()
        with self.assertRaises(ValueError): sample_node(FakeSensor([1], c), 0, clock=c)
        with self.assertRaises(ValueError): sample_node(FakeSensor([float('nan')], c), 3, clock=c)


class GridTests(unittest.TestCase):
    limits = MachineLimits()    # 344 x 310 mm

    def test_default_grid_is_14_by_13(self):
        plan = GridSpec().to_scan_plan(self.limits, settle_s=0)
        nodes = list(plan.nodes())
        self.assertEqual((plan.nx, plan.nz), (14, 13)); self.assertEqual(len(nodes), 182)
        xs = sorted({round(p.x_mm, 4) for _, _, p in nodes}); zs = sorted({round(p.z_mm, 4) for _, _, p in nodes})
        self.assertEqual((len(xs), len(zs)), (14, 13))
        for a, b in zip(xs, xs[1:]): self.assertAlmostEqual(b - a, 24.6, places=4)
        for a, b in zip(zs, zs[1:]): self.assertAlmostEqual(b - a, 23.8, places=4)

    def test_grid_is_centred_and_inside_travel(self):
        plan = GridSpec().to_scan_plan(self.limits)
        self.assertAlmostEqual(plan.x_start, 12.1); self.assertAlmostEqual(plan.x_end, 331.9)
        self.assertAlmostEqual(plan.z_start, 12.2); self.assertAlmostEqual(plan.z_end, 297.8)
        self.assertAlmostEqual(plan.x_start, self.limits.x_max - plan.x_end)    # equal margins left/right
        self.assertAlmostEqual(plan.z_start, self.limits.z_max - plan.z_end)    # equal margins bottom/top

    def test_serpentine_order_and_indices(self):
        nodes = list(GridSpec().to_scan_plan(self.limits).nodes())
        self.assertEqual([(i, j) for i, j, _ in nodes[:3]], [(0, 0), (1, 0), (2, 0)])
        self.assertEqual([(i, j) for i, j, _ in nodes[12:16]], [(12, 0), (13, 0), (13, 1), (12, 1)])  # row 1 runs back
        self.assertEqual(len({(i, j) for i, j, _ in nodes}), 182)                                      # each node once
        for (_, _, a), (_, _, b) in zip(nodes, nodes[1:]):                                             # neighbours only
            self.assertLess(abs(a.x_mm - b.x_mm) + abs(a.z_mm - b.z_mm), 24.7 + 1e-6)

    def test_explicit_origin_and_too_large_grid(self):
        plan = GridSpec(x0_mm=0, z0_mm=0).to_scan_plan(self.limits)
        self.assertEqual((plan.x_start, plan.z_start), (0, 0))
        with self.assertRaises(ValueError): GridSpec(nx=20).to_scan_plan(self.limits)       # 467 mm > 344 mm
        with self.assertRaises(ValueError): GridSpec(x0_mm=30).to_scan_plan(self.limits)    # shifted outside travel


class ScanIntegrationTests(unittest.TestCase):
    def test_scan_writes_node_summary_and_raw_readings(self):
        from backend.contracts import ScanPlan
        with tempfile.TemporaryDirectory() as d:
            c = WindTunnelController(lambda *a: None, output_dir=d)
            c.connect('Simulation'); c.home()
            c.run_scan(ScanPlan(0, 5, 0, 5, 2, 2, 0, 3, 1200))
            summary = next(Path(d).glob('simulation/*.csv')); raw = next(Path(d).glob('simulation/raw/*_raw.csv'))
            with summary.open() as f: rows = list(csv.DictReader(f))
            with raw.open() as f: raw_rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 4); self.assertEqual(len(raw_rows), 12)
            self.assertNotIn("pressure_pa", rows[0]); self.assertNotIn("temperature_c", raw_rows[0])
            self.assertEqual(rows[0]["se_ms"], "")
            self.assertEqual([(r['i'], r['j']) for r in rows], [('0', '0'), ('1', '0'), ('1', '1'), ('0', '1')])
            self.assertTrue(all(r['n_readings'] == '3' and r['source'] == 'SIMULATION' for r in rows))
            first = [float(r['speed_ms']) for r in raw_rows if (r['i'], r['j']) == ('0', '0')]
            self.assertAlmostEqual(float(rows[0]['speed_ms']), sum(first) / 3, places=6)
            self.assertAlmostEqual(float(rows[0]['speed_std_ms']), statistics.stdev(first), places=6)
            times = [float(r['t_s']) for r in raw_rows]; self.assertEqual(times, sorted(times))
            c.disconnect()

    def test_baseline_is_advisory_for_manual_sample_count(self):
        from backend.contracts import ScanPlan
        from backend.measurement.baseline import BaselineResult, recommend_sampling
        from measurement_settings import READINGS_PER_NODE, MAX_READINGS_PER_NODE
        from unittest.mock import patch

        self.assertEqual(READINGS_PER_NODE, 5)
        self.assertEqual(GridSpec().to_scan_plan().samples_per_point, 5)
        # sigma=1, T_int=0.3 -> 60-second recommendation; 600 readings at 10 Hz.
        baseline = BaselineResult(601, 60.0, 10.0, 5.0, 1.0, 0.3)
        rec = recommend_sampling(baseline)
        self.assertAlmostEqual(rec.t_avg_s, 60.0)
        self.assertEqual(rec.n_readings, 600)
        # Reject counts outside the shared GUI/plan range.
        for bad in (0, MAX_READINGS_PER_NODE + 1):
            with self.assertRaises(ValueError):
                ScanPlan(0, 5, 0, 5, 2, 2, 0, bad, 1200).validate(MachineLimits())
        for n in (5, 2, 12, 600):
            with self.subTest(n=n), tempfile.TemporaryDirectory() as d:
                c = WindTunnelController(lambda *a: None, output_dir=d)
                c.connect('Simulation'); c.home()
                c.baseline = (baseline, rec)
                # Fake clock gives actual timestamps without a hardware wait.
                clock = FakeClock()
                sensor = FakeSensor([4, 6], clock)
                sensor.disconnect = lambda: None
                c.sensor = sensor
                def sample_with_clock(sensor, n, cancelled, **kwargs):
                    # Reject any reintroduced mandatory baseline span before it can delay the test.
                    self.assertEqual(kwargs.get('min_span_s', 0), 0)
                    return sample_node(sensor, n, cancelled, clock=clock, sleep=clock.sleep, **kwargs)
                with patch('backend.controller.sample_node', side_effect=sample_with_clock):
                    c.run_scan(ScanPlan(0, 5, 0, 5, 2, 2, 0, n, 1200))
                self.assertEqual(sensor.calls, 4*n)
                with next(Path(d).glob('simulation/*.csv')).open() as f:
                    rows = list(csv.DictReader(f))
                with next(Path(d).glob('simulation/raw/*_raw.csv')).open() as f:
                    raw_rows = list(csv.DictReader(f))
                self.assertEqual(len(rows), 4)
                self.assertEqual(len(raw_rows), 4*n)
                self.assertTrue(all(int(r['n_readings']) == n for r in rows))
                self.assertTrue(all(r['se_ms'] and r['se_target_met'] == 'False' for r in rows))
                self.assertEqual(c.baseline, (baseline, rec))
                c.disconnect()


if __name__ == '__main__':
    unittest.main()
