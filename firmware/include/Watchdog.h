#ifndef WATCHDOG_H
#define WATCHDOG_H

/* F103 IWDG / Due WDT: reset a stalled control loop, then boot into a
 * serviceable fault. Other boards retain their existing behavior.
 * Not yet bench-validated. Due configures WDT in Arduino's early hook. */
#if defined(STM32F103xB) || defined(ANALOG_SERVO_DUE)
void WatchdogCaptureReset(void); /* first call in main, before HAL clears flags */
int WatchdogWasReset(void);
void WatchdogStart(void);
void WatchdogRefresh(void);     /* completed control ticks only */
void WatchdogBeginFlash(void);  /* clamp output and allow a bounded flash stall */
void WatchdogEndFlash(void);
int WatchdogFlashActive(void);
#else
static inline void WatchdogCaptureReset(void) {}
static inline int WatchdogWasReset(void) { return 0; }
static inline void WatchdogStart(void) {}
static inline void WatchdogRefresh(void) {}
static inline void WatchdogBeginFlash(void) {}
static inline void WatchdogEndFlash(void) {}
static inline int WatchdogFlashActive(void) { return 0; }
#endif
#endif
