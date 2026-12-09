"""Protect physical trial provenance and cohort selection in the submission."""
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from physical_report import analyze


class PhysicalReportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.output = tempfile.TemporaryDirectory()
        cls.cfg, cls.metrics, cls.paired, cls.completed, _, cls.summary = analyze(Path(cls.output.name))

    @classmethod
    def tearDownClass(cls):
        cls.output.cleanup()

    def test_abort_endpoints_are_never_counted_as_completed(self):
        self.assertEqual({r['run'] for r in self.completed},
                         {'run02', 'run04', 'run05', 'run06', 'run07', 'run08', 'run10'})
        self.assertEqual({r['run'] for r in self.paired} - {r['run'] for r in self.completed},
                         {'run03', 'run09'})
        self.assertEqual(self.summary['all_measured_endpoints']['n'], 9)
        self.assertEqual(self.summary['n_paired'], 7)

    def test_known_run02_measurement_and_error(self):
        # Independently recorded original ledger measurement, not the requested goal.
        r = next(r for r in self.paired if r['run'] == 'run02')
        self.assertEqual(r['run_folder'], 'run02_20261130T114118_574056Z')
        self.assertAlmostEqual(r['tape_x_m'], 1.355)
        self.assertAlmostEqual(r['tape_y_m'], -.660)
        self.assertAlmostEqual(r['ekf_error_cm'],
                               100 * math.hypot(r['ekf_x_m'] - 1.355, r['ekf_y_m'] + .660))
        self.assertAlmostEqual(self.summary['odom']['mean_error_cm'], 3.4072510750366782)
        self.assertAlmostEqual(self.summary['ekf']['mean_error_cm'], 2.3762363274668226)

    def test_unlogged_measurement_has_no_invented_estimate(self):
        r = next(r for r in self.metrics if r['run'] == 'run11')
        self.assertEqual(r['status'], 'NO_LOG')
        self.assertNotIn('ekf_x_m', r)
        self.assertNotIn('sigma_x_cm', r)
        self.assertNotIn(r, self.paired)


if __name__ == '__main__':
    unittest.main()
