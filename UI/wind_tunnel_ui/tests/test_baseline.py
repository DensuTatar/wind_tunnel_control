import csv
import tempfile
import threading
import unittest
from pathlib import Path
import numpy as np
from backend.contracts import Measurement
from backend.controller import WindTunnelController
from backend.measurement import analyze_baseline, recommend_sampling, record_for


class Clock:
    def __init__(self): self.now = 0.0
    def __call__(self): return self.now
    def sleep(self, s): self.now += s


class Sensor:
    def __init__(self, clock, values, cost=0.01): self.c, self.v, self.cost, self.k = clock, values, cost, 0
    def sample(self):
        self.c.now += self.cost
        x = self.v[self.k % len(self.v)]; self.k += 1
        return Measurement(float(x), None, None)


class AnalysisTests(unittest.TestCase):
    def test_white_noise(self):
        rng = np.random.default_rng(1); dt = 0.01; n = 6000
        r = analyze_baseline(np.arange(n) * dt, 5 + 0.2 * rng.standard_normal(n))
        self.assertAlmostEqual(r.sigma_ms, 0.2, delta=0.01)
        self.assertLess(r.t_int_s, 2 * dt)             # white noise: about dt/2
        self.assertAlmostEqual(r.fs_hz, 100, places=3)

    def test_correlated_noise_has_known_t_int(self):
        # AR(1) with phi: T_int (integral to the zero crossing, i.e. all of the positive tail) = dt*(0.5 + phi/(1-phi))
        rng = np.random.default_rng(2); dt = 0.01; n = 60000; phi = 0.9
        e = rng.standard_normal(n); x = np.zeros(n)
        for k in range(1, n): x[k] = phi * x[k - 1] + e[k]
        r = analyze_baseline(np.arange(n) * dt, 3 + x)
        expected = dt * (0.5 + phi / (1 - phi))
        self.assertAlmostEqual(r.t_int_s, expected, delta=0.35 * expected)
        self.assertGreater(r.t_int_s, 5 * dt)

    def test_linear_drift_is_removed(self):
        rng = np.random.default_rng(3); n = 3000; t = np.arange(n) * 0.01
        r = analyze_baseline(t, 4 + 0.05 * t + 0.1 * rng.standard_normal(n))   # drifts 1.5 m/s over the record
        self.assertAlmostEqual(r.sigma_ms, 0.1, delta=0.01)

    def test_constant_signal_and_bad_input(self):
        r = analyze_baseline(np.arange(100) * 0.01, np.ones(100))
        self.assertEqual(r.sigma_ms, 0.0); self.assertAlmostEqual(r.t_int_s, 0.005)
        with self.assertRaises(ValueError): analyze_baseline([0, 1], [1, 2])

    def test_recommendation(self):
        rng = np.random.default_rng(4); n = 6000
        r = analyze_baseline(np.arange(n) * 0.01, 5 + 0.2 * rng.standard_normal(n))
        rec = recommend_sampling(r, 0.1)
        self.assertAlmostEqual(rec.n_eff_required, (r.sigma_ms / 0.1) ** 2)
        self.assertAlmostEqual(rec.t_avg_s, max(5 / r.fs_hz, 2 * r.t_int_s * rec.n_eff_required))
        self.assertGreaterEqual(rec.n_readings, 5)
        self.assertEqual(recommend_sampling(r, 100.0).n_readings, 5)   # floor of n_min readings


class RecordTests(unittest.TestCase):
    def test_stops_at_duration(self):
        c = Clock(); rec = record_for(Sensor(c, [1], cost=0.01), 1.0, clock=c, sleep=c.sleep)
        self.assertAlmostEqual(rec.span_s, 1.0, delta=0.011); self.assertAlmostEqual(rec.n, 101, delta=2)

    def test_min_interval_caps_rate(self):
        c = Clock(); rec = record_for(Sensor(c, [1], cost=0.0), 1.0, min_interval_s=0.1, clock=c, sleep=c.sleep)
        self.assertAlmostEqual(rec.n, 11, delta=1)

    def test_max_readings_and_cancel(self):
        c = Clock(); self.assertEqual(record_for(Sensor(c, [1]), 100, max_readings=7, clock=c, sleep=c.sleep).n, 7)
        ev = threading.Event(); ev.set()
        with self.assertRaises(InterruptedError): record_for(Sensor(c, [1]), 1, ev, clock=c, sleep=c.sleep)


class ControllerBaselineTests(unittest.TestCase):
    def test_baseline_in_simulation(self):
        events = []
        with tempfile.TemporaryDirectory() as d:
            c = WindTunnelController(lambda k, v=None: events.append((k, v)), output_dir=d)
            c.connect('Simulation')
            with self.assertRaises(RuntimeError): c.run_baseline(0.3)       # not homed
            c.home(); c.run_baseline(0.3)
            done = [v for k, v in events if k == 'baseline_finished'][0]
            self.assertGreater(done['result'].n, 50); self.assertGreater(done['result'].sigma_ms, 0)
            self.assertTrue(c.homed)
            with open(done['path']) as f: rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), done['result'].n)
            c.disconnect()

    def test_cancel_keeps_homing(self):
        with tempfile.TemporaryDirectory() as d:
            c = WindTunnelController(lambda *a: None, output_dir=d)
            c.connect('Simulation'); c.home()
            t = threading.Timer(0.2, c.request_cancel); t.start()
            with self.assertRaises(InterruptedError): c.run_baseline(30)
            self.assertTrue(c.homed)
            c.run_baseline(0.2)         # usable again afterwards
            c.disconnect()


if __name__ == '__main__':
    unittest.main()
