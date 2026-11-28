"""Optional integration checks for the reusable Cortex-M3 trace scaffold."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
QB = ROOT / 'tools/qemu_bench'
TC = Path(os.environ.get('QB_TOOLCHAIN', Path.home() / '.platformio/packages/toolchain-gccarmnoneeabi/bin'))


@unittest.skipUnless(shutil.which('qemu-system-arm') and (TC / 'arm-none-eabi-gcc').exists(),
                     'optional QEMU and ARM toolchain required')
class QemuBenchTests(unittest.TestCase):
    def test_compiler_error_is_not_hidden(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = subprocess.run(['bash', '-c', '. "$1/env.sh"; qb_link "$2/x.elf" "$2/missing.c"',
                                     'bash', str(QB), tmp], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)

    def test_simulator_failure_does_not_publish_counts(self):
        with tempfile.TemporaryDirectory() as tmp:
            for runner in ('run.sh', 'run_fast.sh'):
                with self.subTest(runner=runner):
                    prefix = Path(tmp)/'bad'
                    prefix.with_suffix('.json').write_text('stale result')
                    result = subprocess.run([str(QB/runner), str(prefix)+'.elf', str(prefix)],
                                            capture_output=True, text=True)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertFalse(prefix.with_suffix('.json').exists())

    @unittest.skipUnless(shutil.which('cc') and shutil.which('pkg-config') and Path('/usr/include/qemu-plugin.h').exists(),
                         'optional QEMU plugin development headers required')
    def test_fast_counter_matches_text_tracer(self):
        with tempfile.TemporaryDirectory() as tmp:
            elf = Path(tmp)/'check.elf'
            subprocess.run(['bash', '-c', '. "$1/env.sh"; qb_link "$2" -DQB_SELF_CHECK_QEMU "$1/selfcheck.c"',
                            'bash', str(QB), str(elf)], check=True, capture_output=True)
            for ws in ('0', '1', '2'):
                with self.subTest(ws=ws):
                    env = dict(os.environ, QB_WS=ws)
                    results = []
                    for runner in ('run.sh', 'run_fast.sh'):
                        prefix = Path(tmp)/runner
                        subprocess.run([str(QB/runner), str(elf), str(prefix)], env=env,
                                       check=True, capture_output=True)
                        results.append(json.loads(Path(str(prefix)+'.json').read_text()))
                    self.assertEqual(*results)

    def test_selfcheck_regions_and_cycle_bands(self):
        with tempfile.TemporaryDirectory() as tmp:
            elf = Path(tmp) / 'check.elf'
            subprocess.run(['bash', '-c', '. "$1/env.sh"; qb_link "$2" -DQB_SELF_CHECK_QEMU "$1/selfcheck.c"',
                            'bash', str(QB), str(elf)], check=True, capture_output=True)
            prefix = Path(tmp) / 'counts'
            subprocess.run([str(QB / 'run.sh'), str(elf), str(prefix)], check=True, capture_output=True)
            result = json.loads(prefix.with_suffix('.json').read_text())
            self.assertEqual(set(result), {'udiv', 'flash_lines'})
            for group in result.values():
                self.assertEqual(group['n'], 32)
                self.assertEqual(group['cycles']['ws'], 2)
                for insns, low, estimate, high in group['series']:
                    self.assertGreater(insns, 0)
                    self.assertLessEqual(low, estimate)
                    self.assertLessEqual(estimate, high)
            self.assertFalse(prefix.with_suffix('.log').exists())


if __name__ == '__main__':
    unittest.main()
