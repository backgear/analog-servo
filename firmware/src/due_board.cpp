/* SAM3X bring-up backend. All hardware paths are NOT bench-validated. */
#include <Arduino.h>
#include <initializer_list>
extern "C" {
#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "Encoder.h"
#include "StepDir.h"
#include "Adc.h"
}

// Arduino SAM 1.6.12 declares this weak hook with C++ linkage. A C-linkage
// definition would be a different symbol and leave the disabling hook live.
extern "C" void DueWatchdogSetup(void);
void watchdogSetup(void) { DueWatchdogSetup(); }

extern "C" void HAL_Init(void) {}
extern "C" uint32_t HAL_GetTick(void) { return millis(); }
extern "C" int HAL_GPIO_ReadPin(unsigned, unsigned pin) { return digitalRead(pin); }
extern "C" void HAL_GPIO_WritePin(unsigned, unsigned pin, int value) { digitalWrite(pin, value); }

static void IndexIrq() { EncoderZIndexIsr(); }
static void EndstopIrq() { FaultEndstopIsr(); }
static void OutputPin(unsigned pin, int level) {
  digitalWrite(pin, level); // set latch before switching to output
  pinMode(pin, OUTPUT);
}
extern "C" void GpioInit(void) {
  OutputPin(DUE_DRIVE_ENABLE, HIGH);
  OutputPin(DUE_ZERO_CLAMP, HIGH);
  OutputPin(DUE_BRAKE_RELEASE, LOW);
  OutputPin(DUE_LED, LOW);
  OutputPin(TICK_ACTIVE_PIN, LOW);
  OutputPin(SIGNAL_BUSY_PIN, LOW);
  digitalWrite(DUE_FAULT_OUT, LOW);
  pinMode(DUE_FAULT_OUT, INPUT); // released open drain; external pull-up required
  for (unsigned pin : {DUE_ENC_Z, DUE_ENDSTOP, ANALOG_REVERSE_PIN, HW_ENABLE_PIN})
    pinMode(pin, INPUT_PULLUP);
  attachInterrupt(DUE_ENC_Z, IndexIrq, RISING);
  attachInterrupt(DUE_ENDSTOP, EndstopIrq, FALLING);
  // Keep safety/index interrupts above USB, but below the control tick.
  NVIC_SetPriority(PIOA_IRQn, 2);
  NVIC_SetPriority(PIOB_IRQn, 2);
}
extern "C" void LedWrite(int on) { digitalWrite(DUE_LED, on); }
extern "C" void DriveEnableWrite(int enabled) { digitalWrite(DUE_DRIVE_ENABLE, !enabled); }
extern "C" void ZeroClampWrite(int asserted) { digitalWrite(DUE_ZERO_CLAMP, asserted); }
extern "C" void BrakeReleaseWrite(int released) { digitalWrite(DUE_BRAKE_RELEASE, released); }
extern "C" void FaultOutWrite(int active) { pinMode(DUE_FAULT_OUT, active ? OUTPUT : INPUT); }
extern "C" void PhaseSignWrite(int, int) {} // two-phase topology not offered

extern "C" void Tim4EncoderInit(void) {
  pmc_enable_periph_clk(ID_TC6);
  // TC block 2, local channel 0: PC25/TIOA6 (D5), PC26/TIOB6 (D4).
  // Avoid block 0's D13/TIOB0: that pin also drives the onboard LED.
  PIO_Configure(PIOC, PIO_PERIPH_B, PIO_PC25B_TIOA6 | PIO_PC26B_TIOB6, PIO_DEFAULT);
  TC2->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKDIS;
  TC2->TC_CHANNEL[0].TC_IDR = 0xffffffff;
  TC2->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_XC0;
  // EDGPHA=1 counts edges on both phases (4x). No external trigger:
  // position runs freely; the index is a separate GPIO latch, not a reset.
  TC2->TC_BMR = TC_BMR_QDEN | TC_BMR_POSEN | TC_BMR_EDGPHA;
  TC2->TC_CHANNEL[0].TC_CCR = TC_CCR_CLKEN | TC_CCR_SWTRG;
}
extern "C" uint16_t Tim4GetCount(void) { return (uint16_t)TC2->TC_CHANNEL[0].TC_CV; }

// SAM3X has no STM32-style ETR + software DIR timer. Initial Mode A backend
// counts in an interrupt; maximum reliable pulse rate must be measured.
static volatile uint32_t stepCount;
static uint16_t lastStepCount;
static void StepIrq() {
  stepCount += digitalRead(DUE_DIR) ? 1u : UINT32_MAX;
}
extern "C" void StepDirInit(void) {
  stepCount = 0;
  lastStepCount = 0;
  pinMode(DUE_STEP, INPUT_PULLUP);
  pinMode(DUE_DIR, INPUT_PULLUP);
  attachInterrupt(DUE_STEP, StepIrq, RISING);
  NVIC_SetPriority(PIOD_IRQn, 2);
}
extern "C" int32_t StepDirGetDeltaCounts(void) {
  uint16_t now = (uint16_t)stepCount;
  int32_t delta = (int16_t)(now - lastStepCount);
  lastStepCount = now;
  return delta;
}
extern "C" void StepDirDirIsr(void) {} // direction sampled at each STEP edge

extern "C" void ControlTickTimerInit(void) {
  pmc_enable_periph_clk(ID_TC3);
  TC_Configure(TC1, 0, TC_CMR_TCCLKS_TIMER_CLOCK1 | TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC);
  TC_SetRC(TC1, 0, 42000); // MCK/2 = 42 MHz, exactly 1 kHz
  TC1->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;
  NVIC_ClearPendingIRQ(TC3_IRQn);
  NVIC_SetPriority(TC3_IRQn, 1);
  NVIC_EnableIRQ(TC3_IRQn);
  TC_Start(TC1, 0);
}
extern "C" void TC3_Handler(void) {
  TC_GetStatus(TC1, 0);
  // Catch an endstop already held at boot, not only a later falling edge.
  if (digitalRead(DUE_ENDSTOP) == LOW) FaultEndstopIsr();
  AppControlTick();
}

// D6 = PC24/PWML7, D7 = PC23/PWML6. With CPOL=0 the low outputs are
// active-high, including exact static-low at duty=0. External RCs required.
extern "C" void Tim3PwmInit(void) {
  pmc_enable_periph_clk(ID_PWM);
  for (unsigned ch : {6u, 7u}) {
    PWMC_ConfigureChannel(PWM, ch, PWM_CMR_CPRE_MCK, 0, 0);
    PWMC_SetPeriod(PWM, ch, TIM3_PWM_ARR + 1u);
    PWMC_SetDutyCycle(PWM, ch, 0);
    PWMC_EnableChannel(PWM, ch);
  }
  PIO_Configure(PIOC, PIO_PERIPH_B, PIO_PC24B_PWML7 | PIO_PC23B_PWML6, PIO_DEFAULT);
}
extern "C" void Tim3PwmSetDuty(uint32_t pos, uint32_t neg) {
  PWMC_SetDutyCycle(PWM, 7, pos);
  PWMC_SetDutyCycle(PWM, 6, neg);
}

extern "C" void AdcInit(void) {
  pmc_enable_periph_clk(ID_ADC);
  ADC->ADC_CR = ADC_CR_SWRST;
  ADC->ADC_MR = ADC_MR_PRESCAL(41) | ADC_MR_STARTUP_SUT64 |
                ADC_MR_TRACKTIM(3) | ADC_MR_TRANSFER(1) | ADC_MR_FREERUN_ON;
  ADC->ADC_CHER = ADC_CHER_CH7; // Due A0 = PA16/AD7; 12-bit, 0..3.3 V only
  ADC->ADC_CR = ADC_CR_START;
}
extern "C" int32_t AdcGetVelocityRaw(void) { return (int32_t)ADC->ADC_CDR[7]; }

void setup() { DueServoMain(); }
void loop() {}
