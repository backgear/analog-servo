/*
 * Mode C (analog velocity) scale/hysteresis math. See Analog.h.
 */
#include "Analog.h"

static int32_t sScaleQ8 = 0;
static int32_t sHysteresisCounts = 0;
static int32_t sLastActedOnRaw = 0;
static int     sHaveLast = 0;

static int32_t Abs32(int32_t v) { return v < 0 ? -v : v; }

void AnalogVelocitySetConfig(int32_t scaleQ8, int32_t hysteresisCounts) {
  sScaleQ8 = scaleQ8;
  sHysteresisCounts = hysteresisCounts;
}

void AnalogVelocityReset(void) {
  sHaveLast = 0;
}

static int64_t MagnitudeQ8(int32_t rawAdcCode) {
  if (!sHaveLast || sHysteresisCounts <= 0 ||
      Abs32(rawAdcCode - sLastActedOnRaw) >= sHysteresisCounts) {
    sLastActedOnRaw = rawAdcCode;
    sHaveLast = 1;
  }

  return (int64_t)sLastActedOnRaw * sScaleQ8;
}

int64_t AnalogVelocityTickQ8(int32_t rawAdcCode, int reversed) {
  int64_t magnitude = MagnitudeQ8(rawAdcCode);
  return reversed ? -magnitude : magnitude;
}

int32_t AnalogVelocityTick(int32_t rawAdcCode, int reversed) {
  /* Retain this integer API's existing rounding/sign convention. The motion
   * path uses Q8 directly so a fractional command is not lost here. */
  int32_t magnitude = (int32_t)(MagnitudeQ8(rawAdcCode) >> 8);
  return reversed ? -magnitude : magnitude;
}
