#ifndef ANALOG_H
#define ANALOG_H

#include <stdint.h>

/* Mode C converts ADC codes and a reverse-pin level into signed velocity.
 * Keep the fractional Q8 result through the motion path: truncating to
 * whole counts/tick makes one velocity step equal 1000 counts/s at 1 kHz.
 * Pure fixed-point math, no HAL. See Adc.h for the raw input source.
 * Q8 here is counts per nominal 1 ms tick, not torque-command units. */

/* scaleQ8: Q8.8 fixed point (256 == gain of 1.0 -- one raw ADC LSB becomes
 * one count/tick of velocity), same convention as Control.c's gains.
 * hysteresisCounts: minimum raw-ADC-code movement (same LSB scale as
 * rawAdcCode, NOT counts/tick) required before the value actually acted on
 * is allowed to change again -- a Schmitt-trigger-style filter so pot
 * wiper/wiring noise doesn't chatter the commanded velocity back and forth
 * by a count or two every tick. <= 0 disables the filter (every tick's raw
 * code is acted on immediately). Neither value is tuned -- see
 * ConfigStore.c's defaults comment. */
void AnalogVelocitySetConfig(int32_t scaleQ8, int32_t hysteresisCounts);

/* Forces the next velocity-conversion call to act on whatever raw code
 * it's given immediately, instead of first having to clear the hysteresis
 * band around a stale remembered code. Call when entering Mode C (see
 * main.c's AppSetServoMode()) so switching into analog mode never inherits
 * a stale acted-on value from before the switch (or from before boot). */
void AnalogVelocityReset(void);

/* Preferred motion-path API: signed Q8 counts per nominal 1 ms tick.
 * Computes acted_on_raw * scaleQ8 without dropping fractional bits. Uses
 * int64_t so full-scale ADC input and int32 scale cannot overflow the result.
 * Same hysteresis/reset state as the integer API; call one API per tick.
 * Written and host-tested, not bench-validated. */
int64_t AnalogVelocityTickQ8(int32_t rawAdcCode, int reversed);

/* Integer API. rawAdcCode is the ADC's latest
 * raw reading (see AdcGetVelocityRaw() in Adc.h); reversed is the
 * reverse-pin's current level (nonzero == reverse). Returns the resulting
 * signed velocity, counts/tick -- apply the configured scale to whichever
 * raw code is currently "acted on" (see hysteresisCounts above), then
 * negate if reversed. */
int32_t AnalogVelocityTick(int32_t rawAdcCode, int reversed);

#endif /* ANALOG_H */
