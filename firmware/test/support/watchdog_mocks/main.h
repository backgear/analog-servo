/* Register-only host fixture; does not model LSI timing or reset hardware. */
#ifndef WATCHDOG_MOCK_MAIN_H
#define WATCHDOG_MOCK_MAIN_H
#include <stdint.h>
typedef struct { volatile uint32_t KR, PR, RLR, SR; } WatchdogTestIwdg;
typedef struct { volatile uint32_t CSR; } WatchdogTestRcc;
extern WatchdogTestIwdg watchdogTestIwdg;
extern WatchdogTestRcc watchdogTestRcc;
extern int watchdogTestFrozen;
#define IWDG (&watchdogTestIwdg)
#define RCC (&watchdogTestRcc)
#define RCC_CSR_IWDGRSTF (1U << 29)
#define RCC_CSR_RMVF (1U << 24)
#define __HAL_DBGMCU_FREEZE_IWDG() (watchdogTestFrozen = 1)
void OutputForceSafe(void);
#endif
