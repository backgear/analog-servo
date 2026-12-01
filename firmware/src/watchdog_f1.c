/* Recover a stalled control loop without silently re-arming the drive.
 * Not yet bench-validated. The external zero clamp must default asserted
 * while reset leaves its GPIO high-impedance; software cannot cover reset.
 */
#include "main.h"
#include "Watchdog.h"

/* LSI is nominally 40 kHz: /4, 200 counts = 20 ms. At 30..60 kHz this
 * is about 26.7..13.3 ms, not a two-missed-tick detector.
 * A bounded 250 ms window covers startup after IWDG reset and flash erase/
 * program stalls. Flash operations hold zero torque throughout that window.
 */
#define RUN_RELOAD 199U
#define SERVICE_RELOAD 2499U

static int sWasReset;
static int sStarted;
static volatile int sFlashActive;

static void SetReload(uint32_t reload) {
  IWDG->KR = 0x5555U;
  IWDG->PR = 0U;                 /* divide LSI by 4 */
  IWDG->RLR = reload;
  while (IWDG->SR != 0U) {}      /* hardware sync; an active IWDG bounds a hang */
  IWDG->KR = 0xAAAAU;
}

void WatchdogCaptureReset(void) {
  /* Capture before HAL/clock setup can clear the reset flags. */
  sWasReset = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0U;
  RCC->CSR |= RCC_CSR_RMVF;
  __HAL_DBGMCU_FREEZE_IWDG();
  if (sWasReset) {
    IWDG->KR = 0xCCCCU;           /* ensure LSI runs before register sync */
    SetReload(SERVICE_RELOAD);
  }
}

int WatchdogWasReset(void) { return sWasReset; }

void WatchdogStart(void) {
  IWDG->KR = 0xCCCCU;             /* starts LSI; required before SetReload */
  SetReload(RUN_RELOAD);
  sStarted = 1;
}

void WatchdogRefresh(void) {
  /* No superloop/USB feeds. A flash stall must also remain bounded. */
  if (sStarted && !sFlashActive) IWDG->KR = 0xAAAAU;
}

int WatchdogFlashActive(void) { return sFlashActive; }

void WatchdogBeginFlash(void) {
  sFlashActive = 1;
  OutputForceSafe();
  if (sStarted) SetReload(SERVICE_RELOAD);
}

void WatchdogEndFlash(void) {
  if (sStarted) SetReload(RUN_RELOAD);
  sFlashActive = 0;              /* next normal output write may release clamp */
}
