/*
 * Polarity-learn pass/fail decision. See Polarity.h.
 */
#include "Polarity.h"

int PolarityLearnEvaluate(int32_t movedForward, int32_t movedReverse,
                           int8_t *outSign, int *outAsymmetric) {
  *outAsymmetric = 0;
  int32_t absFwd = (movedForward < 0) ? -movedForward : movedForward;
  int32_t absRev = (movedReverse < 0) ? -movedReverse : movedReverse;
  if (absFwd < POLARITY_LEARN_MIN_MOVEMENT_COUNTS ||
      absRev < POLARITY_LEARN_MIN_MOVEMENT_COUNTS) {
    return 0;
  }
  if ((movedForward > 0) == (movedReverse > 0)) {
    return 0;   /* opposite torques moved the shaft the same way */
  }
  int32_t larger  = (absFwd > absRev) ? absFwd : absRev;
  int32_t smaller = (absFwd > absRev) ? absRev : absFwd;
  if ((larger - smaller) * 100 > smaller * POLARITY_LEARN_ASYMMETRY_PERCENT) {
    *outAsymmetric = 1;
    return 0;
  }
  *outSign = (movedForward >= 0) ? 1 : -1;
  return 1;
}

/* Even phases wait for rest, odd phases pulse. */
enum { PHASE_REST_FIRST, PHASE_FORWARD, PHASE_REST_BETWEEN, PHASE_REVERSE, PHASE_REST_LAST };

static void NextPhase(PolarityRun *run, int32_t position) {
  run->phase++;
  run->reference = position;
  run->ticks = 0;
  run->stillTicks = 0;
}

void PolarityRunStart(PolarityRun *run, int32_t position, int32_t pulseTicks) {
  *run = (PolarityRun){ .phase = PHASE_REST_FIRST, .pulseTicks = pulseTicks, .reference = position };
}

PolarityRunStatus PolarityRunTick(PolarityRun *run, int32_t position, int *outDirection) {
  *outDirection = 0;
  run->ticks++;

  if (run->phase == PHASE_FORWARD || run->phase == PHASE_REVERSE) {
    *outDirection = (run->phase == PHASE_FORWARD) ? 1 : -1;
    if (run->ticks >= run->pulseTicks) {
      if (run->phase == PHASE_FORWARD) run->movedForward = position - run->reference;
      else                             run->movedReverse = position - run->reference;
      NextPhase(run, position);
    }
    return POLARITY_RUN_BUSY;
  }

  int32_t drift = position - run->reference;
  if (drift > POLARITY_LEARN_SETTLE_TOLERANCE_COUNTS ||
      drift < -POLARITY_LEARN_SETTLE_TOLERANCE_COUNTS) {
    run->reference = position;
    run->stillTicks = 0;
  } else {
    run->stillTicks++;
  }
  if (run->stillTicks >= POLARITY_LEARN_SETTLE_STILL_TICKS) {
    if (run->phase == PHASE_REST_LAST) return POLARITY_RUN_DONE;
    NextPhase(run, position);
  } else if (run->ticks >= POLARITY_LEARN_SETTLE_TIMEOUT_TICKS) {
    /* Also after the last pulse: a shaft that keeps turning at zero torque
     * means an output offset or a drive that is not following commands. */
    return POLARITY_RUN_NO_SETTLE;
  }
  return POLARITY_RUN_BUSY;
}
