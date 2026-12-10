"""The ESP32 reports the raw sensor voltage; the PC converts it to m/s and writes both to the CSV files."""
import csv
import math
import statistics
import tempfile
import threading
import unittest
from pathlib import Path
from backend.contracts import Measurement, ScanPlan, SensorTimeout
from backend.controller import WindTunnelController
from backend.custom_esp32_adapter import CustomESP32
from backend.measurement.fs7 import voltage_to_speed, speed_to_voltage
from backend.measurement.sampling import sample_node
from measurement_settings import FS7_U0_V, FS7_K, FS7_N
from test_custom import FakeSerial


def rows(path):
    with Path(path).open() as f:
        return list(csv.DictReader(f))


def header(path):
    with Path(path).open() as f:
        return next(csv.reader(f))


class CalibrationTests(unittest.TestCase):
    def test_constants_are_the_supplied_calibration(self):
        self.assertEqual((FS7_U0_V, FS7_K, FS7_N), (1.5964, 0.657, 0.5165))

    def test_matches_the_supplied_formula(self):
        for u in (1.7, 2.0, 3.0, 3.9):
            expected = ((u * u - FS7_U0_V ** 2) / (FS7_K * FS7_U0_V ** 2)) ** (1 / FS7_N)
            self.assertAlmostEqual(voltage_to_speed(u), expected, places=9)
        self.assertAlmostEqual(voltage_to_speed(3.0), 13.6206, places=3)    # same value the old firmware test used

    def test_zero_at_and_below_u0_and_round_trip(self):
        for u in (0.0, 1.0, FS7_U0_V):
            self.assertEqual(voltage_to_speed(u), 0.0)
        for v in (0.5, 5.0, 20.0, 50.0):
            self.assertAlmostEqual(voltage_to_speed(speed_to_voltage(v)), v, places=6)
        self.assertEqual(speed_to_voltage(0.0), FS7_U0_V)
        self.assertTrue(math.isnan(voltage_to_speed(math.nan)))


class AdapterTests(unittest.TestCase):
    def adapter(self, fake):
        a = CustomESP32('FAKE', lambda *args, **kwargs: fake, 0); a.connect(); self.addCleanup(a.disconnect); return a

    def test_voltage_is_converted_on_the_pc_and_kept(self):
        fake = FakeSerial(); fake.voltage = '3.000000'
        r = self.adapter(fake).read_measurement()
        self.assertAlmostEqual(r.voltage_v, 3.0); self.assertAlmostEqual(r.speed_ms, 13.6206, places=3)

    def test_below_u0_speed_is_zero_but_voltage_is_kept(self):
        fake = FakeSerial(); fake.voltage = '1.250000'
        r = self.adapter(fake).read_measurement()
        self.assertEqual(r.speed_ms, 0.0); self.assertAlmostEqual(r.voltage_v, 1.25)

    def test_old_firmware_that_sends_m_per_s_is_refused_at_connect(self):
        fake = FakeSerial(); fake.pong = 'WINDTUNNEL_CUSTOM_V2'
        with self.assertRaises(RuntimeError): CustomESP32('FAKE', lambda *args, **kwargs: fake, 0).connect()

    def test_node_sample_averages_the_raw_voltages(self):
        class S:
            n = 0
            def sample(self):
                self.n += 1; return Measurement(1.0, None, None, voltage_v=2.0 + 0.1 * self.n)
        node = sample_node(S(), 3)
        self.assertEqual(node.voltages_v, (2.1, 2.2, 2.3)); self.assertAlmostEqual(node.mean_voltage_v, 2.2)
        self.assertAlmostEqual(node.summary().voltage_v, 2.2)


class CsvTests(unittest.TestCase):
    def test_voltage_is_the_new_last_column_in_all_files(self):
        with tempfile.TemporaryDirectory() as d:
            c = WindTunnelController(lambda *a: None, output_dir=d)
            c.connect('Simulation'); c.home()
            c.run_baseline(1.0)
            c.run_scan(ScanPlan(0, 5, 0, 5, 2, 2, 0, 3, 1200))
            base = next(Path(d).glob('simulation/baseline/*.csv'))
            node = next(Path(d).glob('simulation/scan_*.csv'))
            raw = next(Path(d).glob('simulation/raw/*_raw.csv'))
            self.assertEqual(header(base), ['k', 't_s', 'speed_ms', 'voltage_v'])
            self.assertEqual(header(raw), ['i', 'j', 'k', 't_s', 'speed_ms', 'voltage_v'])
            self.assertEqual(header(node)[-2:], ['status', 'voltage_v'])
            self.assertEqual(header(node)[:-1][-1], 'status')      # all earlier columns keep their place
            # the voltage belongs to the speed: speed = calibration(voltage)
            for r in rows(base)[:20] + rows(raw):
                self.assertAlmostEqual(voltage_to_speed(float(r['voltage_v'])), float(r['speed_ms']), places=2)
            # the node voltage is the mean of that node's raw voltages
            first = [float(r['voltage_v']) for r in rows(raw) if (r['i'], r['j']) == ('0', '0')]
            self.assertAlmostEqual(float(rows(node)[0]['voltage_v']), statistics.mean(first), places=5)
            c.disconnect()

    def test_failed_node_has_empty_voltage(self):
        class Flaky:
            n = 0
            def connect(self): pass
            def disconnect(self): pass
            def sample(self):
                self.n += 1
                if self.n == 4: raise SensorTimeout('x')
                return Measurement(5.0, None, None, voltage_v=2.5)
        with tempfile.TemporaryDirectory() as d:
            c = WindTunnelController(lambda *a: None, output_dir=d)
            c.connect('Simulation'); c.home(); c.sensor = Flaky()
            c.run_scan(ScanPlan(0, 5, 0, 5, 2, 2, 0, 3, 1200))
            node = rows(next(Path(d).glob('simulation/scan_*.csv')))
            self.assertEqual([r['status'] for r in node], ['OK', 'SENSOR_FAILED', 'OK', 'OK'])
            self.assertEqual(node[1]['voltage_v'], ''); self.assertEqual(node[0]['voltage_v'], '2.500000')
            c.disconnect()


if __name__ == '__main__':
    unittest.main()
