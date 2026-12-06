#ifndef DUE_GPIO_H
#define DUE_GPIO_H
#include "DueCompat.h"
/* Arduino pin numbers, not PIO bit masks. port is unused by the C bridge. */
#define ANALOG_REVERSE_GPIO_PORT 0
#define ANALOG_REVERSE_PIN 24
#define HW_ENABLE_GPIO_PORT 0
#define HW_ENABLE_PIN 25
#define TICK_ACTIVE_GPIO_PORT 0
#define TICK_ACTIVE_PIN 30
#define SIGNAL_BUSY_GPIO_PORT 0
#define SIGNAL_BUSY_PIN 31
#define DUE_ENC_A 5
#define DUE_ENC_B 4
#define DUE_ENC_Z 22
#define DUE_ENDSTOP 23
#define DUE_STEP 26
#define DUE_DIR 27
#define DUE_DRIVE_ENABLE 28
#define DUE_ZERO_CLAMP 29
#define DUE_FAULT_OUT 32
#define DUE_BRAKE_RELEASE 33
#define DUE_LED 13
void GpioInit(void);
void LedWrite(int on);
void DriveEnableWrite(int enabled);
void FaultOutWrite(int active);
void ZeroClampWrite(int asserted);
void BrakeReleaseWrite(int released);
void PhaseSignWrite(int channel, int negative);
#endif
