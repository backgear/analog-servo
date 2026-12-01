"""Exercise F103 watchdog register writes without pretending to test timing."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class WatchdogTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("cc"), "host C compiler required")
    def test_register_sequence(self):
        support = ROOT / "firmware/test/support"
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "watchdog-test"
            subprocess.run([
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-DSTM32F103xB", "-I", str(support / "watchdog_mocks"),
                "-I", str(ROOT / "firmware/include"),
                str(support / "watchdog_register_main.c"),
                str(ROOT / "firmware/src/watchdog_f1.c"), "-o", str(exe),
            ], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
