"""Check the servo workload contract without requiring QEMU or ittybench."""
from concurrent.futures import Future, ThreadPoolExecutor
import importlib.util
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import threading
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('motion_bench_runner',
                                             ROOT / 'tools/motion_bench/run.py')
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


class MotionBenchTests(unittest.TestCase):
    def test_named_case_selection(self):
        names = ['first', 'random-moving', 'last']
        self.assertEqual(runner.selected_cases(names, []), list(enumerate(names)))
        self.assertEqual(runner.selected_cases(names, ['random-moving']), [(1, 'random-moving')])
        self.assertEqual(runner.selected_cases(names, ['last', 'first']), [(0, 'first'), (2, 'last')])
        for requested in (['missing'], ['first', 'first']):
            with self.assertRaises(ValueError):
                runner.selected_cases(names, requested)

    def test_experiment_define(self):
        self.assertEqual(runner.experiment_define('MOTION_BIT_CLASSIFY=1'), 'MOTION_BIT_CLASSIFY=1')
        for value in ('-include=file', 'FLAG', 'FLAG=1 -O3', 'FLAG=1\n'):
            with self.assertRaises(runner.argparse.ArgumentTypeError):
                runner.experiment_define(value)

    def test_shared_workload(self):
        names, samples = runner.workload(
            (ROOT / 'firmware/test/support/MotionBenchCases.h').read_text())
        self.assertEqual(len(names), 19)
        self.assertEqual(samples, 256)
        self.assertEqual(names[0], 'rest-1')

    def fixture(self):
        return {'rest-1-candidate': {'n': 256}}

    def test_cumulative_digests(self):
        self.assertEqual(runner.completed_case(self.fixture(), '# bench 0 256 123 456\n',
                                               0, 'rest-1', 256), [123, 456])

    def test_reject_incomplete_case(self):
        for output in ('', '# bench 1 256 123 456\n', '# bench 0 255 123 456\n',
                       '# bench 0 256 123 456\n# bench 0 256 123 456\n'):
            with self.subTest(output=output), self.assertRaises(ValueError):
                runner.completed_case(self.fixture(), output, 0, 'rest-1', 256)
        for groups in ({}, {'rest-1-baseline': {'n': 256}},
                       dict(self.fixture(), **{'rest-1-baseline': {'n': 256}}),
                       {name: {'n': 255} for name in self.fixture()}):
            with self.subTest(groups=groups), self.assertRaises(ValueError):
                runner.completed_case(groups, '# bench 0 256 123 456\n', 0, 'rest-1', 256)

    @unittest.skipUnless(shutil.which('cc') and shutil.which('nm'), 'host C compiler and nm required')
    def test_split_digests_match_contiguous_workload(self):
        firmware = ROOT / 'firmware'
        driver = (ROOT / 'tools/motion_bench/bench.c').read_text()
        with tempfile.TemporaryDirectory() as directory:
            tmp = Path(directory)
            stub = tmp / 'semi.c'
            stub.write_text('#include <stdio.h>\nvoid semi_puts(const char *s) { fputs(s, stdout); }\n')
            source = tmp / 'bench.c'
            elf = tmp / 'bench'
            command = ['cc', '-O2', '-I' + str(firmware / 'include'),
                       '-I' + str(firmware / 'test/support'), str(source), str(stub)]
            command += [str(firmware / name) for name in runner.SOURCES[2:5]]
            command += ['-lm', '-o', str(elf)]
            source.write_text(driver.replace(
                'c = BENCH_CASE; c < BENCH_CASE + 1',
                'c = 0; c < MOTION_BENCH_CASE_COUNT'))
            subprocess.run(command + ['-DBENCH_CASE=0', '-DBENCH_COMPARE_BASELINE=1'],
                           check=True, capture_output=True)
            output = subprocess.check_output([str(elf)], text=True)
            expected = list(map(int, re.search(r'# bench 0 256 (\d+) (\d+)', output).groups()))
            source.write_text(driver)
            names, samples = runner.workload((firmware / runner.SOURCES[0]).read_text())
            for compare in (False, True):
                digests = [2166136261, 2166136261]
                for index, name in enumerate(names):
                    flags = [f'-DBENCH_CASE={index}',
                             f'-DBENCH_DIGEST_0={digests[0]}U',
                             f'-DBENCH_DIGEST_1={digests[1]}U']
                    if compare:
                        flags.append('-DBENCH_COMPARE_BASELINE=1')
                    subprocess.run(command + flags, check=True, capture_output=True)
                    output = subprocess.check_output([str(elf)], text=True)
                    suffixes = ('-baseline', '-candidate') if compare else ('-candidate',)
                    self.assertEqual(output.splitlines()[:-1],
                                     [f'{name}{suffix} {samples}' for suffix in suffixes])
                    groups = {name + suffix: {'n': samples} for suffix in suffixes}
                    digests = runner.completed_case(groups, output, index, name, samples, compare)
                self.assertEqual(digests[1], expected[1])
                if compare:
                    self.assertEqual(digests, expected)
                else:
                    self.assertEqual(digests[0], 2166136261)
                    symbols = subprocess.check_output(['nm', str(elf)], text=True)
                    self.assertNotIn('BaselineMotionPrepare', symbols)

    def test_reject_unsafe_or_duplicate_names(self):
        for names in ('{"../escape"', '{"rest" {"rest"', ''):
            with self.subTest(names=names), self.assertRaises(ValueError):
                runner.workload('#define MOTION_BENCH_SAMPLES 256\n' + names)


class ReplayTests(unittest.TestCase):
    def test_snapshot_includes_rust_sources_and_hashes_but_not_build_output(self):
        with tempfile.TemporaryDirectory() as directory:
            tmp = Path(directory)
            upstream = tmp / 'upstream/harness'
            upstream.mkdir(parents=True)
            (upstream / 'count.py').write_text('# fixture\n')
            crate = upstream.parent / 'rust/count_rust'
            (crate / 'src').mkdir(parents=True)
            (crate / 'target').mkdir()
            for name in ('Cargo.toml', 'Cargo.lock', 'src/main.rs', 'target/count_rust'):
                (crate / name).write_text(name)
            destination = tmp / 'snapshot/harness'
            hashes = runner.snapshot_harness(upstream, destination)
            self.assertEqual(hashes, runner.harness_hashes(destination))
            self.assertIn('rust/count_rust/src/main.rs', hashes)
            self.assertNotIn('rust/count_rust/target/count_rust', hashes)
            self.assertFalse((destination.parent / 'rust/count_rust/target').exists())
            (destination.parent / 'rust/count_rust/src/main.rs').write_text('changed')
            self.assertNotEqual(hashes, runner.harness_hashes(destination))

    def test_snapshot_accepts_python_only_harness(self):
        with tempfile.TemporaryDirectory() as directory:
            tmp = Path(directory)
            upstream = tmp / 'upstream/harness'
            upstream.mkdir(parents=True)
            (upstream / 'count.py').write_text('# fixture\n')
            destination = tmp / 'snapshot/harness'
            hashes = runner.snapshot_harness(upstream, destination)
            self.assertEqual(set(hashes), {'count.py'})

    def test_parallel_replays_and_backpressure(self):
        started = [threading.Event(), threading.Event()]
        release = threading.Event()
        room_done = threading.Event()

        def replay(index):
            started[index].set()
            if not release.wait(5):
                raise RuntimeError('test worker timed out')
            return {'index': index}

        with patch.object(runner, 'replay_case', replay), ThreadPoolExecutor(2) as executor:
            pool = runner.Replays(executor, 2)
            pool.submit('first', 0)
            pool.submit('second', 1)
            try:
                self.assertTrue(all(event.wait(2) for event in started))
                waiter = threading.Thread(target=lambda: (pool.room(), room_done.set()))
                waiter.start()
                self.assertFalse(room_done.wait(0.05), 'collection must wait at the limit')
            finally:
                release.set()
            waiter.join(2)
            self.assertFalse(waiter.is_alive())
            self.assertEqual(pool.finish(), {'first': {'index': 0}, 'second': {'index': 1}})

    def test_worker_failure_stops_collection(self):
        failure = Future()
        failure.set_exception(ValueError('replay mismatch'))
        pool = runner.Replays(None, 4)
        pool.pending[failure] = 'broken'
        with self.assertRaisesRegex(ValueError, 'replay mismatch'):
            pool.room()

    def test_replay_verifies_before_publishing_html(self):
        for match in (True, False):
            with self.subTest(match=match), tempfile.TemporaryDirectory() as directory:
                tmp = Path(directory)
                prefix = tmp / 'case'
                for ext in ('elf', 'pcs', 'out'):
                    prefix.with_suffix('.' + ext).write_text('fixture')
                prefix.with_suffix('.json').write_text('{}' if match else '{"different": true}')
                (tmp / 'count.py').write_text(
                    'import pathlib, sys\n'
                    'pathlib.Path(sys.argv[sys.argv.index("--flamegraph") + 1]).write_text("html")\n'
                    'print("{}", end="")\n')
                if match:
                    result = runner.replay_case(tmp, prefix, 1, dict(os.environ))
                    self.assertEqual(set(result), {'elf', 'pcs', 'json', 'html'})
                    self.assertEqual(prefix.with_suffix('.html').read_text(), 'html')
                else:
                    with self.assertRaisesRegex(ValueError, 'differs from plugin'):
                        runner.replay_case(tmp, prefix, 1, dict(os.environ))
                    self.assertFalse(prefix.with_suffix('.html').exists())
                self.assertFalse(prefix.with_suffix('.html.tmp').exists())

    def test_positive_jobs(self):
        self.assertEqual(runner.positive_int('4'), 4)
        for value in ('0', '-1'):
            with self.assertRaises(runner.argparse.ArgumentTypeError):
                runner.positive_int(value)


if __name__ == '__main__':
    unittest.main()
