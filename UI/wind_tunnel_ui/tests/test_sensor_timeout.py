import csv
import json
import tempfile
import threading
import unittest
from pathlib import Path
from backend.contracts import Measurement, ScanPlan, SensorTimeout
from backend.controller import WindTunnelController
from backend.custom_esp32_adapter import CustomESP32, SharedSensor
from test_custom import FakeSerial


def adapter(fake):
    a = CustomESP32('FAKE', lambda *args, **kwargs: fake, 0); a.connect(); return a


class LinkTests(unittest.TestCase):
    def test_timeout_keeps_session_and_homing_and_discards_late_reply(self):
        fake = FakeSerial(); fake.drop_measure_at = {2}
        a = adapter(fake); self.addCleanup(a.disconnect)
        a.home(threading.Event())
        self.assertEqual(a.read_measurement().speed_ms, 0)
        before = len(fake.writes)
        with self.assertRaises(SensorTimeout): a.read_measurement()       # reply never arrives in time
        self.assertTrue(a.homed); self.assertFalse(a._broken)
        self.assertNotIn(b'!', fake.writes[before:])                      # no hold was sent
        self.assertEqual(a.read_measurement().speed_ms, 0)                # NOT the late reply (99)
        self.assertEqual(a.move_to(__import__('backend.contracts', fromlist=['Position']).Position(10, 10), 1200, threading.Event()).x_mm, 10)

    def test_dead_link_is_still_fatal(self):
        fake = FakeSerial(); fake.drop_measure_at = {1}
        a = adapter(fake); self.addCleanup(a.disconnect)
        fake.no_ping = True                                                # link stops answering after connect
        with self.assertRaises(TimeoutError): a.read_measurement()
        self.assertTrue(a._broken)
        with self.assertRaises(RuntimeError): a.read_measurement()


class FlakySensor:
    """Raises SensorTimeout on the listed call numbers (1-based)."""
    def __init__(self, fail_calls): self.fail, self.calls = set(fail_calls), 0
    def sample(self):
        self.calls += 1
        if self.calls in self.fail: raise SensorTimeout('test')
        return Measurement(5.0, None, None)
    def disconnect(self): pass


class ScanTests(unittest.TestCase):
    def test_failed_node_is_skipped_flagged_and_scan_continues(self):
        events = []
        with tempfile.TemporaryDirectory() as d:
            c = WindTunnelController(lambda k, v=None: events.append((k, v)), output_dir=d)
            c.connect('Simulation'); c.home()
            c.sensor = FlakySensor({5})          # 3 readings/node: call 5 = second reading of node 2 (partial node)
            c.run_scan(ScanPlan(0, 5, 0, 5, 2, 2, 0, 3, 1200))
            with next(Path(d).glob('simulation/scan_*.csv')).open() as f: rows = list(csv.DictReader(f))
            with next(Path(d).glob('simulation/raw/*_raw.csv')).open() as f: raw = list(csv.DictReader(f))
            self.assertEqual([r['status'] for r in rows], ['OK', 'SENSOR_FAILED', 'OK', 'OK'])
            bad = rows[1]
            self.assertEqual((bad['i'], bad['j']), ('1', '0')); self.assertEqual(bad['speed_ms'], ''); self.assertEqual(bad['n_readings'], '0')
            self.assertEqual(len(raw), 9)                                         # failed node's partial readings dropped
            self.assertNotIn(('1', '0'), {(r['i'], r['j']) for r in raw})
            self.assertEqual([r['n_readings'] for r in rows if r['status'] == 'OK'], ['3', '3', '3'])
            self.assertEqual(sum(1 for k, _ in events if k == 'node_failed'), 1)
            self.assertEqual([v for k, v in events if k == 'scan_finished'][0]['failed'], 1)
            self.assertTrue(c.homed)
            c.disconnect()

    def test_baseline_summary_files(self):
        with tempfile.TemporaryDirectory() as d:
            c = WindTunnelController(lambda *a: None, output_dir=d)
            c.connect('Simulation'); c.home(); c.run_baseline(0.3)
            summary = json.loads(next(Path(d).glob('simulation/baseline/*.json')).read_text())
            self.assertEqual(summary['n_readings'], c.baseline[0].n); self.assertAlmostEqual(summary['sigma_ms'], c.baseline[0].sigma_ms)
            c.run_scan(ScanPlan(0, 5, 0, 5, 2, 2, 0, 3, 1200))
            side = json.loads(next(Path(d).glob('simulation/scan_*_baseline.json')).read_text())
            self.assertAlmostEqual(side['t_int_s'], c.baseline[0].t_int_s)
            c.disconnect()


if __name__ == '__main__':
    unittest.main()
