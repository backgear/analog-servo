"""Check solver work across the shared bench without hardware or timing claims."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SolverWorkTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('cc'), 'host C compiler required')
    def test_shared_bench_and_near_convergence_regressions(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp)/'solver-work'
            subprocess.run(['cc', '-O2', '-DMOTION_DIAGNOSTICS',
                            '-I'+str(ROOT/'firmware/include'),
                            '-I'+str(ROOT/'firmware/test/support'),
                            str(ROOT/'firmware/test/support/motion_solver_work.c'),
                            str(ROOT/'firmware/src/MotionReference.c'),
                            str(ROOT/'firmware/src/MotionRoots.c'),
                            str(ROOT/'firmware/src/IntSqrt.c'), '-lm', '-o', str(exe)],
                           check=True, capture_output=True)
            result = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
            self.assertIn('max iterations=', result.stdout)


if __name__ == '__main__':
    unittest.main()
