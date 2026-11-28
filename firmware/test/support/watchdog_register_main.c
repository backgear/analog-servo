/* Exercise the actual F103 watchdog module against register storage. */
#include <assert.h>
#include "main.h"
#include "Watchdog.h"

WatchdogTestIwdg watchdogTestIwdg;
WatchdogTestRcc watchdogTestRcc;
int watchdogTestFrozen;
static int safeCalls;
void OutputForceSafe(void) { safeCalls++; }

int main(void) {
  WatchdogCaptureReset();
  assert(!WatchdogWasReset());
  assert(watchdogTestFrozen);
  assert(RCC->CSR & RCC_CSR_RMVF);
  WatchdogRefresh();
  assert(IWDG->KR == 0U);         /* not started on ordinary boot */

  RCC->CSR = RCC_CSR_IWDGRSTF;
  WatchdogCaptureReset();
  assert(WatchdogWasReset());
  assert(IWDG->RLR == 2499U);     /* bounded recovery-startup allowance */
  assert(IWDG->KR == 0xAAAAU);

  WatchdogStart();
  assert(IWDG->PR == 0U);
  assert(IWDG->RLR == 199U);
  IWDG->KR = 0U;
  WatchdogRefresh();
  assert(IWDG->KR == 0xAAAAU);

  WatchdogBeginFlash();
  assert(WatchdogFlashActive());
  assert(safeCalls == 1);
  assert(IWDG->RLR == 2499U);
  IWDG->KR = 0U;
  WatchdogRefresh();
  assert(IWDG->KR == 0U);         /* control IRQ cannot hide a stuck flash op */
  WatchdogEndFlash();
  assert(!WatchdogFlashActive());
  assert(IWDG->RLR == 199U);
  assert(IWDG->KR == 0xAAAAU);
  return 0;
}
