/*
 * Cascaded position(P) -> velocity(PI) control core. See Control.h.
 *
 * Anti-windup: conditional integration (freeze/undo this tick's integral
 * contribution only when saturating AND the error would drive further into
 * that same-direction clamp) -- chosen over back-calculation because it
 * needs no extra tuning gain and is the simplest correct choice for a single
 * output clamp, appropriate for a tier-1 pass.
 */
#include "Control.h"
#include "FixedMath.h"
#include <limits.h>
#include "Output.h"   /* TORQUE_FULL_SCALE only -- a plain #define, no HAL dependency,
                         so this stays natively testable. */

/* Struct-initializer fallback only -- inert in the real firmware, where
 * main.c's boot sequence always calls ApplyConfigToModules() (which calls
 * ControlSetGains() from ConfigStore.c's ConfigDataSetDefaults(), or a
 * loaded flash record) before ControlInit(NULL) ever runs, so this value is
 * never actually observed there. 1:1 here is just a convenient round number
 * for native tests that pass their own explicit ControlGains anyway -- NOT a
 * recommendation; see ConfigStore.c's ConfigDataSetDefaults() for the actual
 * real-hardware default and why 1:1 would be a bad choice there. */
static ControlGains sGains = {
  .posGainQ8 = 256,
  .velGainKpQ8 = 256,
  .velGainKiQ8 = 0,
  .velocityClamp = 10000,
  .torqueClampMin = -TORQUE_FULL_SCALE,
  .torqueClampMax = TORQUE_FULL_SCALE,
};

/* Keep velocity errors in Q8 and accumulated torque in Q16. The optional
 * velocity noise band softens P only; I always receives the full error so
 * persistent fractional corrections are not discarded. See Control.h. */
static int64_t sVelIntegralQ16 = 0;
static int64_t sFilteredVelocityQ8 = 0;
/* Finite-window P-feedback average: 1,2,4,8,16 samples. Keep history even
 * when bypassed so hot filter changes cannot resurrect stale measurements. */
static int32_t sVelocityHistory[16];
static int sVelocityHistoryIndex = 0;
static int sVelocityFilterInitialized = 0;
static int64_t sPreviousReferenceVelocityQ8 = 0;
static int64_t sReferenceAccelerationQ8 = 0;
static int32_t sLastVelocityTarget = 0;
static int32_t sLastPositionError = 0;
static int64_t sLastVelocityReferenceQ8, sLastVelocityErrorQ8, sLastControlErrorQ8;
static int32_t sTorqueScaleQ8 = 256;   /* 256 = 100%, no scaling -- see ControlSetTorqueScale() */

void ControlInit(const ControlGains *gains) {
  if (gains) sGains = *gains;
  sVelIntegralQ16 = 0;
  sFilteredVelocityQ8 = 0;
  sVelocityHistoryIndex = 0;
  sVelocityFilterInitialized = 0;
  sPreviousReferenceVelocityQ8 = 0;
  sReferenceAccelerationQ8 = 0;
  sLastVelocityTarget = 0;
  sLastPositionError = 0;
  sLastVelocityReferenceQ8 = sLastVelocityErrorQ8 = sLastControlErrorQ8 = 0;
  sTorqueScaleQ8 = 256;
}

void ControlSetGains(const ControlGains *gains) { if (gains) sGains = *gains; }
const ControlGains *ControlGetGains(void) { return &sGains; }

void ControlSetTorqueScale(int32_t scaleQ8) { sTorqueScaleQ8 = scaleQ8; }

static int64_t Clamp64(int64_t v, int64_t lo, int64_t hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

static int32_t RoundQ16(int64_t v) {
  return (int32_t)(v >= 0 ? (v + 32768) / 65536 : -((-v + 32768) / 65536));
}

static int32_t VelocityTickQ8(int64_t targetQ8, int32_t measuredVelocity, int64_t torqueFeedforwardQ16) {
  int64_t measuredQ8 = (int64_t)measuredVelocity * 256;
  int shift = sGains.velocityFilterShift;
  if (shift < 0) shift = 0;
  if (shift > 4) shift = 4;
  if (!sVelocityFilterInitialized) {
    for (int i=0;i<16;i++) sVelocityHistory[i] = measuredVelocity;
    sVelocityFilterInitialized = 1;
  }
  sVelocityHistory[sVelocityHistoryIndex] = measuredVelocity;
  int window = 1 << shift;
  int64_t sum = 0;
  for (int i=0;i<window;i++)
    sum += sVelocityHistory[(sVelocityHistoryIndex + 16 - i) & 15];
  sVelocityHistoryIndex = (sVelocityHistoryIndex + 1) & 15;
  /* Average only P's measurement, preserving fractional velocity in Q8.
   * Two samples add 0.5 tick group delay, and exactly cancel alternating
   * one-count differences. Position, reference, I and fault input stay raw. */
  sFilteredVelocityQ8 = DivPow2TowardZero64(sum * 256, (unsigned)shift);
  sLastVelocityTarget = (int32_t)(targetQ8 / 256);
  int64_t errorQ8 = targetQ8 - measuredQ8;
  sLastVelocityReferenceQ8 = targetQ8;
  sLastVelocityErrorQ8 = errorQ8;
  int64_t pErrorQ8 = targetQ8 - sFilteredVelocityQ8;
  if (sGains.velocityErrorDeadbandCounts > 0) {
    int64_t bandQ8 = (int64_t)sGains.velocityErrorDeadbandCounts * 256;
    /* Continuous soft band: half slope inside, normal slope outside, with
     * no boundary jump. Signed division keeps the mapping symmetric; Q8
     * rounding can retain one extra fractional LSB. Never modify I's error. */
    pErrorQ8 -= Clamp64(pErrorQ8, -bandQ8, bandQ8) / 2;
  }
  sLastControlErrorQ8 = pErrorQ8;
  int64_t pQ16 = pErrorQ8 * sGains.velGainKpQ8;
  int64_t candidateQ16 = sVelIntegralQ16 + errorQ8 * sGains.velGainKiQ8;
  int64_t loQ16 = (int64_t)sGains.torqueClampMin * sTorqueScaleQ8 * 256;
  int64_t hiQ16 = (int64_t)sGains.torqueClampMax * sTorqueScaleQ8 * 256;
  /* Clamp integral state as well as output to prevent unbounded state on
   * runtime gain/limit changes. Include fractional bits in anti-windup. */
  candidateQ16 = Clamp64(candidateQ16, loQ16, hiQ16);
  int64_t rawQ16 = pQ16 + candidateQ16 + torqueFeedforwardQ16;
  if (!((rawQ16 > hiQ16 && errorQ8 > 0) || (rawQ16 < loQ16 && errorQ8 < 0)))
    sVelIntegralQ16 = candidateQ16;
  return RoundQ16(Clamp64(rawQ16, loQ16, hiQ16));
}

int32_t ControlTick(int32_t positionTarget, int32_t positionActual,
                     int32_t velocityActual, uint32_t dtCycles) {
  sPreviousReferenceVelocityQ8 = 0;
  sReferenceAccelerationQ8 = 0;
  return ControlTickWithVelocity(positionTarget, positionActual, velocityActual, 0, dtCycles);
}

int32_t ControlTickWithVelocity(int32_t positionTarget, int32_t positionActual,
                                int32_t velocityActual, int32_t referenceVelocity,
                                uint32_t dtCycles) {
  return ControlTickWithReferenceQ8(positionTarget, positionActual, velocityActual,
                                     (int64_t)referenceVelocity * 256, dtCycles);
}

int32_t ControlTickWithReferenceQ8(int32_t positionTarget, int32_t positionActual,
                                   int32_t velocityActual, int64_t referenceVelocityQ8,
                                   uint32_t dtCycles) {
  return ControlTickWithReferenceLimitQ8(positionTarget, positionActual, velocityActual,
      referenceVelocityQ8, sGains.velocityClamp, dtCycles);
}

int32_t ControlTickWithReferenceLimitQ8(int32_t positionTarget, int32_t positionActual,
                                        int32_t velocityActual, int64_t referenceVelocityQ8,
                                        int32_t velocityLimit, uint32_t dtCycles) {
  (void)dtCycles;
  if (velocityLimit < 0) velocityLimit = 0;
  if (velocityLimit > sGains.velocityClamp) velocityLimit = sGains.velocityClamp;
  int64_t error = (int64_t)positionTarget - positionActual;
  sLastPositionError = (int32_t)error;
  int64_t targetQ8 = error * sGains.posGainQ8 + referenceVelocityQ8;
  int64_t speedLimitQ8 = (int64_t)velocityLimit * 256;
  int64_t accelerationQ8 = referenceVelocityQ8 - sPreviousReferenceVelocityQ8;
  sPreviousReferenceVelocityQ8 = referenceVelocityQ8;
  /* The integer trajectory alternates 1/2-count velocity increments for
   * fractional acceleration. Average those causal increments to avoid
   * clipping a physically reasonable mean feedforward into torque spikes.
   * alpha=1/2 adds about one tick of lag; validated separately on the bench. */
  sReferenceAccelerationQ8 = (sReferenceAccelerationQ8 + accelerationQ8) / 2;
  int64_t torqueFFQ16 = sReferenceAccelerationQ8 * sGains.accelerationFeedforwardQ8;
  return VelocityTickQ8(Clamp64(targetQ8, -speedLimitQ8, speedLimitQ8), velocityActual, torqueFFQ16);
}

int32_t ControlVelocityTick(int32_t velocityTarget, int32_t velocityActual, uint32_t dtCycles) {
  (void)dtCycles;
  sPreviousReferenceVelocityQ8 = 0;
  sReferenceAccelerationQ8 = 0;
  return VelocityTickQ8((int64_t)velocityTarget * 256, velocityActual, 0);
}

void ControlReset(void) {
  sVelIntegralQ16 = 0;
  sFilteredVelocityQ8 = 0;
  sVelocityHistoryIndex = 0;
  sVelocityFilterInitialized = 0;
  sPreviousReferenceVelocityQ8 = 0;
  sReferenceAccelerationQ8 = 0;
  sLastVelocityTarget = 0;
  sLastPositionError = 0;
  sLastVelocityReferenceQ8 = sLastVelocityErrorQ8 = sLastControlErrorQ8 = 0;
  sTorqueScaleQ8 = 256;
}

int32_t ControlGetLastVelocityTarget(void) { return sLastVelocityTarget; }
int32_t ControlGetLastPositionError(void) { return sLastPositionError; }
int64_t ControlGetVelocityIntegralQ16(void) { return sVelIntegralQ16; }

static int32_t DiagnosticRoundQ8(int64_t value) {
  int64_t rounded = value >= 0 ? (value + 128) / 256 : -((-value + 128) / 256);
  return (int32_t)Clamp64(rounded, INT32_MIN, INT32_MAX);
}

void ControlGetVelocitySample(ControlVelocitySample *out) {
  out->reference = DiagnosticRoundQ8(sLastVelocityReferenceQ8);
  out->filtered = DiagnosticRoundQ8(sFilteredVelocityQ8);
  out->error = DiagnosticRoundQ8(sLastVelocityErrorQ8);
  out->controlError = DiagnosticRoundQ8(sLastControlErrorQ8);
}
