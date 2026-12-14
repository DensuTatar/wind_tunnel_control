"""Probe map events: what the GUI map is told about planned and visited nodes."""
import unittest

from backend.measurement import refinement as ref
from tests import test_refinement as tr

PLAN, P = tr.PLAN, tr.P


class MapEventTests(unittest.TestCase):
    make = tr.RoundTests.make                       # reuse the simulated machine of the refinement tests, not its tests
    baseline_and_sweep = tr.RoundTests.baseline_and_sweep

    def maps(self, name):
        return [d for k, d in self.events if k == name]

    def test_coarse_sweep_announces_the_grid_and_every_visit_in_order(self):
        c = self.make(fail_at={(40.0, 0.0)})
        c.run_baseline(0.3)
        self.events.clear()
        c.run_scan(PLAN)
        plans, visits = self.maps("map_plan"), self.maps("map_visit")
        self.assertEqual(len(plans), 1)
        self.assertTrue(plans[0]["reset"]); self.assertEqual(plans[0]["stage"], "coarse")
        expected = [(p.x_mm, p.z_mm) for p in PLAN.points()]
        self.assertEqual(plans[0]["points"], expected)                     # 6 x 5 = 30, serpentine order
        self.assertEqual([(v["x"], v["z"]) for v in visits], expected)
        self.assertEqual([v["ok"] for v in visits].count(False), 1)        # the failed node is reported as failed
        self.assertFalse(visits[2]["ok"])

    def test_plan_follows_the_grid_settings(self):
        from backend.contracts import ScanPlan
        c = self.make()
        c.run_baseline(0.3)
        self.events.clear()
        c.run_scan(ScanPlan(0, 60, 0, 40, 4, 3, 0.0, 2, 1200))
        self.assertEqual(len(self.maps("map_plan")[0]["points"]), 12)

    def test_refinement_announces_context_centres_then_midpoints(self):
        c = self.make()
        self.baseline_and_sweep(c)
        sweep = c.prepare_refinement()
        self.events.clear()
        params = P(seed=11, spot_fraction=1.0)
        c.run_refinement(sweep, params)
        plans = self.maps("map_plan")
        self.assertEqual([p["stage"] for p in plans], ["context", "centre", "midpoint"])
        self.assertTrue(plans[0]["reset"]); self.assertFalse(plans[1]["reset"]); self.assertFalse(plans[2]["reset"])
        self.assertEqual(len(plans[0]["points"]), 30)                      # the coarse grid as background
        a = ref.analyse(sweep, params)
        planned = ref.nearest_neighbour_order((0.0, 0.0), ref.centre_targets(a))
        self.assertEqual(plans[1]["points"], [(t.x_mm, t.z_mm) for t in planned])   # whole centre path known up front
        visits = self.maps("map_visit")
        self.assertEqual([(v["x"], v["z"]) for v in visits], plans[1]["points"] + plans[2]["points"])
        # the centre plan comes before any visit, the midpoint plan after the last centre visit
        order = [k for k, _ in self.events if k in ("map_plan", "map_visit")]
        self.assertEqual(order[:2], ["map_plan", "map_plan"])
        self.assertEqual(order.index("map_plan", 2), 2 + len(plans[1]["points"]))


class LiveBaselineTests(unittest.TestCase):
    def test_every_baseline_reading_is_streamed_to_the_gui(self):
        make = tr.RoundTests.make
        t = type("T", (unittest.TestCase,), {"make": make, "runTest": lambda self: None})()
        c = t.make()
        c.run_baseline(0.3)
        live = [d for k, d in t.events if k == "baseline_reading"]
        import csv
        from pathlib import Path
        fin = [d for k, d in t.events if k == "baseline_finished"][0]
        with Path(fin["path"]).open(newline="") as f:
            saved = list(csv.DictReader(f))
        self.assertEqual(len(live), len(saved))                       # one live event per recorded reading
        self.assertTrue(all("speed_ms" in d and "voltage_v" in d for d in live))
        self.assertAlmostEqual(live[0]["speed_ms"], float(saved[0]["speed_ms"]))


if __name__ == "__main__":
    unittest.main()
