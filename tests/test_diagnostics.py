import unittest

from sim.diagnostics import RuntimeDiagnostics, TickObservation


class RuntimeDiagnosticsTests(unittest.TestCase):
    def test_reports_bounded_window_rates_drops_and_connections(self):
        diagnostics = RuntimeDiagnostics(history=2)
        diagnostics.observe(TickObservation(1, 0.02, 1, 3, 2, ("/scan", "/odom")))
        diagnostics.observe(TickObservation(2, 0.01, 2, 1, 1, ("/scan",)))
        diagnostics.observe(TickObservation(3, 0.03, 1, 0, 0, ("/clock",)))
        report = diagnostics.report()
        self.assertEqual(report["tick"], 3)
        self.assertEqual(report["window_ticks"], 2)
        self.assertEqual(report["dropped_frames_total"], 3)
        self.assertEqual(report["topics"]["/scan"]["total_frames"], 2)
        self.assertAlmostEqual(report["topics"]["/scan"]["rate_hz"], 1 / 0.04)
        self.assertEqual(report["queued_frames"], 0)


if __name__ == "__main__":
    unittest.main()
