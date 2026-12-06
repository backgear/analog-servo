/* Bound a stalled control loop and report watchdog resets without re-arming.
 * SAM3X hardware behavior is not yet bench-validated.
 */
#include "main.h"
#include "Watchdog.h"

/* SLCK/128 is nominally 256 Hz. A fixed ~250 ms timeout covers startup as
 * well as runtime: WDT_MR is write-once, so there is no later short/long
 * timeout switch. Actual timeout depends on the slow clock's tolerance.
 */
#define DUE_WATCHDOG_TICKS 64U
#define DUE_RESET_TYPE_WATCHDOG 2U

static int sWasReset;
static int sStarted;
static volatile int sFlashActive;

/* Called by the strong C++ watchdogSetup() wrapper in due_board.cpp,
 * before init()/setup(). The core's default hook would disable WDT and
 * consume the one permitted mode write. No linker-script changes needed.
 */
void DueWatchdogSetup(void) {
  uint32_t resetType = (RSTC->RSTC_SR & RSTC_SR_RSTTYP_Msk) >> RSTC_SR_RSTTYP_Pos;
  sWasReset = resetType == DUE_RESET_TYPE_WATCHDOG;
  WDT->WDT_MR = WDT_MR_WDV(DUE_WATCHDOG_TICKS) | WDT_MR_WDD(0xfffU) |
                WDT_MR_WDRSTEN | WDT_MR_WDDBGHLT;
  /* WDRPROC=0 resets peripherals too; WDD=max permits feeds at any time.
   * Pause only while debugger-halted, not in idle/sleep. Never feed here:
   * startup must reach its first completed control tick within the timeout.
   */
}

void WatchdogCaptureReset(void) { /* captured earlier by DueWatchdogSetup() */ }
int WatchdogWasReset(void) { return sWasReset; }
void WatchdogStart(void) { sStarted = 1; }
void WatchdogRefresh(void) {
  if (sStarted && !sFlashActive)
    WDT->WDT_CR = WDT_CR_KEY(0xa5U) | WDT_CR_WDRSTT;
}
int WatchdogFlashActive(void) { return sFlashActive; }
void WatchdogBeginFlash(void) {
  sFlashActive = 1;
  OutputForceSafe();
  /* No flash backend yet. A future operation must fit this fixed timeout;
   * it cannot extend WDT_MR or feed from a flash wait loop.
   */
}
void WatchdogEndFlash(void) { sFlashActive = 0; }
