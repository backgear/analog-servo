"""Report formatting is host-only; it does not require QEMU or an ARM compiler."""
import copy
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('qemu_report', Path(__file__).parent/'qemu_bench'/'report.py')
report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)


class ReportTests(unittest.TestCase):
    def fixture(self):
        return {'prepare': {'n': 2, 'cycles': {'ws': 2},
                            'series': [[100, 20000, 30000, 38400], [110, 21000, 31000, 36000]]}}

    def test_explicit_milliseconds_and_clock(self):
        text = report.render(self.fixture())
        self.assertIn('**32 MHz**', text)
        self.assertIn('**1.2000 ms**', text)
        self.assertIn('**10 ms**', text)
        self.assertIn('fits these modeled cases', text)
        self.assertIn('not hardware timing', text)
        self.assertEqual(text, report.render(copy.deepcopy(self.fixture())))

    def test_clock_and_budget_change_result(self):
        text = report.render(self.fixture(), mhz=16, budget_ms=2)
        self.assertIn('**2.4000 ms**', text)
        self.assertIn('does not fit', text)

    def test_budget_can_exclude_comparison_baseline(self):
        groups = self.fixture()
        groups['baseline'] = {'n': 1, 'cycles': {'ws': 2},
                              'series': [[100, 100000, 200000, 400000]]}
        text = report.render(groups, budget_match='prepare')
        self.assertIn('**1.2000 ms**', text)
        self.assertIn('fits these modeled cases', text)
        self.assertIn('| baseline |', text)
        with self.assertRaises(ValueError): report.render(groups, budget_match='missing')

    def test_reject_incomplete_or_invalid_counts(self):
        for groups in ({}, {'bad|cell': self.fixture()['prepare']}):
            with self.assertRaises(ValueError):
                report.render(groups)
        groups = self.fixture()
        groups['prepare']['n'] = 3
        with self.assertRaises(ValueError): report.render(groups)
        groups['prepare']['n'] = 2
        groups['prepare']['series'][0][2] = 999999
        with self.assertRaises(ValueError): report.render(groups)
        for clock in (0, -1, float('nan'), float('inf')):
            with self.assertRaises(ValueError): report.render(self.fixture(), mhz=clock)


if __name__ == '__main__':
    unittest.main()
