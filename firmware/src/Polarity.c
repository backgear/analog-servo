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
  int32_t larger  = (absFwd > absRev) ? absFwd : absRev;
  int32_t smaller = (absFwd > absRev) ? absRev : absFwd;
  if ((larger - smaller) * 100 > smaller * POLARITY_LEARN_ASYMMETRY_PERCENT) {
    *outAsymmetric = 1;
    return 0;
  }
  *outSign = (movedForward >= 0) ? 1 : -1;
  return 1;
}
