"""Host checks for Due watchdog policy and ST-Link upload command ordering.

Register writes are mocked; these tests do not validate SAM3X hardware.
"""
import pathlib
import runpy
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


class FakeEnv(dict):
    def subst(self, value):
        return "stlink"

    def Replace(self, **values):
        self.update(values)


class DueUploadTests(unittest.TestCase):
    def load_script(self, flags):
        env = FakeEnv(UPLOADERFLAGS=flags)
        scope = runpy.run_path(
            str(ROOT / "firmware/scripts/due_upload.py"),
            init_globals={"Import": lambda name: None, "env": env},
        )
        return env, scope["flash_boot_flags"]

    def test_verify_then_select_flash_then_reset(self):
        prefix = ["-f", "interface/stlink.cfg", "-f", "target/at91sam3ax_8x.cfg", "-c"]
        env, _ = self.load_script(prefix + ["program {$SOURCE}  verify reset; shutdown;"])
        self.assertEqual(env["UPLOADERFLAGS"], prefix + [
            "program {$SOURCE}  verify; at91sam3 gpnvm set 1; reset run; shutdown;"
        ])

    def test_reject_changed_or_ambiguous_platform_command(self):
        _, rewrite = self.load_script(["program {$SOURCE} verify reset; shutdown;"])
        for flags in ([], ["program {$SOURCE} verify; shutdown;"],
                      ["program {one} verify reset; shutdown;", "program {two} verify reset; shutdown;"]):
            with self.subTest(flags=flags), self.assertRaises(RuntimeError):
                rewrite(flags)


@unittest.skipUnless(shutil.which("cc"), "host C compiler required")
class DueWatchdogTests(unittest.TestCase):
    def test_built_elf_overrides_cpp_hook(self):
        elf = ROOT / "firmware/.pio/build/analog_servo_due/firmware.elf"
        nm = shutil.which("nm")
        if not elf.exists() or not nm:
            self.skipTest("built Due ELF and nm required")
        symbols = subprocess.run([nm, "-C", str(elf)], check=True,
                                 capture_output=True, text=True).stdout
        self.assertRegex(symbols, r"(?m)^[0-9a-fA-F]+ T watchdogSetup\(\)$")
        self.assertNotIn("_watchdogDefaultSetup", symbols)

    def test_mode_feed_gating_and_reset_detection(self):
        header = r'''
#include <stdint.h>
typedef struct { uint32_t WDT_CR, WDT_MR; } FakeWdt;
typedef struct { uint32_t RSTC_SR; } FakeRstc;
extern FakeWdt fakeWdt;
extern FakeRstc fakeRstc;
#define WDT (&fakeWdt)
#define RSTC (&fakeRstc)
#define RSTC_SR_RSTTYP_Pos 8
#define RSTC_SR_RSTTYP_Msk (7u << 8)
#define WDT_MR_WDV(v) ((v) & 0xfffu)
#define WDT_MR_WDD(v) (((v) & 0xfffu) << 16)
#define WDT_MR_WDRSTEN (1u << 13)
#define WDT_MR_WDDBGHLT (1u << 28)
#define WDT_CR_KEY(v) ((v) << 24)
#define WDT_CR_WDRSTT 1u
void OutputForceSafe(void);
'''
        harness = r'''
#include <assert.h>
#include "main.h"
#include "Watchdog.h"
FakeWdt fakeWdt;
FakeRstc fakeRstc;
static int safeCalls;
void OutputForceSafe(void) { ++safeCalls; }
void DueWatchdogSetup(void);
int main(void) {
  fakeRstc.RSTC_SR = 0; /* power-on */
  DueWatchdogSetup();
  const uint32_t mode = 64u | (0xfffu << 16) | (1u << 13) | (1u << 28);
  assert(fakeWdt.WDT_MR == mode); /* reset enabled, no disable/idle/proc-only bits */
  assert(fakeWdt.WDT_CR == 0); /* startup never feeds */
  WatchdogCaptureReset();
  assert(!WatchdogWasReset());
  WatchdogRefresh();
  assert(fakeWdt.WDT_CR == 0); /* no feed before control is started */
  WatchdogStart();
  assert(fakeWdt.WDT_CR == 0);
  WatchdogRefresh();
  assert(fakeWdt.WDT_CR == 0xa5000001u);
  fakeWdt.WDT_CR = 0;
  WatchdogBeginFlash();
  assert(safeCalls == 1 && WatchdogFlashActive());
  WatchdogRefresh();
  assert(fakeWdt.WDT_CR == 0); /* a flash stall is bounded too */
  WatchdogEndFlash();
  assert(!WatchdogFlashActive());
  WatchdogRefresh();
  assert(fakeWdt.WDT_CR == 0xa5000001u);
  assert(fakeWdt.WDT_MR == mode); /* Start/Flash never rewrite the mode */
  for (unsigned type = 0; type < 8; ++type) {
    fakeRstc.RSTC_SR = type << 8;
    DueWatchdogSetup(); /* model a fresh reset for reset-reason capture */
    WatchdogCaptureReset();
    assert(WatchdogWasReset() == (type == 2));
  }
}
'''
        with tempfile.TemporaryDirectory() as directory:
            tmp = pathlib.Path(directory)
            (tmp / "main.h").write_text(header)
            (tmp / "test.c").write_text(harness)
            binary = tmp / "test"
            subprocess.run([
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-DANALOG_SERVO_DUE",
                "-I", str(tmp), "-I", str(ROOT / "firmware/include"),
                str(ROOT / "firmware/src/due_watchdog.c"), str(tmp / "test.c"),
                "-o", str(binary),
            ], check=True, capture_output=True, text=True)
            subprocess.run([str(binary)], check=True, capture_output=True, text=True)


if __name__ == "__main__":
    unittest.main()
