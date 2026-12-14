"""When a MEASURE reply is missing, the error says what the link showed (nothing / late / corrupted / reset)."""
import tempfile
import threading
import unittest
from pathlib import Path
from backend.contracts import SensorTimeout, ScanPlan
from backend.controller import WindTunnelController
from backend.custom_esp32_adapter import CustomESP32
from test_custom import FakeSerial


def adapter(fake):
    a = CustomESP32('FAKE', lambda *args, **kwargs: fake, 0); a.connect(); return a


class DiagnosisTests(unittest.TestCase):
    def provoke(self, **fake_attrs):
        fake = FakeSerial()
        a = adapter(fake); self.addCleanup(a.disconnect)
        a.home(threading.Event())
        a.read_measurement()                                    # one good reply first
        for k, v in fake_attrs.items():
            setattr(fake, k, v)
        with self.assertRaises(Exception) as ctx:
            a.read_measurement()
        return a, ctx.exception

    def test_late_reply(self):
        a, e = self.provoke(drop_measure_at={2})
        self.assertIsInstance(e, SensorTimeout)
        self.assertIn("late reply", str(e)); self.assertIn("arrived after the time limit", e.detail)
        self.assertIn("0 byte(s) received", e.detail); self.assertIn("PING answered after", e.detail)

    def test_nothing_received(self):
        a, e = self.provoke(lose_at={2})
        self.assertIsInstance(e, SensorTimeout); self.assertIn("nothing received", str(e))
        self.assertIn("0 byte(s) received", e.detail); self.assertIn("last good reply", e.detail)

    def test_corrupted_reply(self):
        a, e = self.provoke(garble_at={2})
        self.assertIsInstance(e, SensorTimeout); self.assertIn("corrupted data", str(e))
        self.assertIn("'0K,MEASURE,1.5,NA,NA'", e.detail)                    # the damaged line is shown

    def test_esp32_reset_is_recognised_and_unhomes(self):
        a, e = self.provoke(boot_at={2})
        self.assertIsInstance(e, SensorTimeout); self.assertIn("ESP32 reset", str(e))
        self.assertIn("BROWNOUT_RST", e.detail)
        self.assertFalse(a.homed)                                            # the ESP32 lost its reference

    def test_dead_link_says_ping_unanswered(self):
        fake = FakeSerial()
        a = adapter(fake); self.addCleanup(a.disconnect)
        fake.lose_at = {1}; fake.no_ping = True
        with self.assertRaises(TimeoutError) as ctx:
            a.read_measurement()
        self.assertIn("PING also unanswered", str(ctx.exception)); self.assertTrue(a._broken)


class LoggedTests(unittest.TestCase):
    def test_baseline_failure_is_logged_to_event_and_file(self):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        events = []
        c = WindTunnelController(lambda k, d: events.append((k, d)), output_dir=tmp.name)
        fake = FakeSerial(); fake.lose_at = {20}
        c.motion = CustomESP32('FAKE', lambda *a, **k: fake, 0); c.motion.connect(); self.addCleanup(c.motion.disconnect)
        from backend.custom_esp32_adapter import SharedSensor
        c.sensor = SharedSensor(c.motion); c.connected = True; c.homed = True; c.source = "REAL"
        c.motion.home(c.cancel)
        with self.assertRaises(SensorTimeout):
            c.run_baseline(5.0)
        texts = [d["text"] for k, d in events if k == "link_diagnostic"]
        self.assertEqual(len(texts), 1); self.assertIn("baseline after 19 readings", texts[0]); self.assertIn("nothing received", texts[0])
        log = (Path(tmp.name) / "real" / "link_diagnostics.log").read_text()
        self.assertIn("baseline after 19 readings", log)


if __name__ == "__main__":
    unittest.main()
