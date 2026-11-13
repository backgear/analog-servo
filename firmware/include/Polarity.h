#ifndef POLARITY_H
#define POLARITY_H

#include <stdint.h>

/* Pure decision logic for the polarity-learn commissioning step (see
 * main.c's AppPolarityLearn/AppControlTick and docs/README.md).
 *
 * Given the raw encoder movement observed during two test pulses -- one with
 * +torque, one with -torque -- decides whether it's large enough in BOTH
 * directions to trust as a genuine polarity determination, and whether the
 * two directions' magnitudes are suspiciously uneven. Rather than blindly
 * reporting "learned" with the meaningless default sign of +1 when nothing
 * actually moved (a disconnected/seized motor or an unplugged encoder would
 * otherwise silently "succeed"), or when the motor moves fine one way and is
 * severely weak/dead the other way (seen on the bench with a Hall-sequencing
 * wiring fault on an external BLDC drive -- that previously only surfaced
 * later as a zero_encoder fault during real moves, far from the actual root
 * cause). */

#define POLARITY_LEARN_MIN_MOVEMENT_COUNTS 8   /* tune on the bench, per direction */

/* Flag if the larger direction's movement exceeds the smaller by more than
   this percent. 20% is tighter than an earlier 4x-multiplier design --
   normal cogging/stiction variation between directions is still expected
   and shouldn't trip this, but it should catch meaningfully uneven
   commutation, not just a near-total dead zone in one direction. Tune on
   the bench. */
#define POLARITY_LEARN_ASYMMETRY_PERCENT 20

/* Returns 1 (learned; *outSign set to +1 or -1 from movedForward's
 * direction) only if BOTH |movedForward| and |movedReverse| are >=
 * POLARITY_LEARN_MIN_MOVEMENT_COUNTS AND the two magnitudes aren't severely
 * asymmetric (see POLARITY_LEARN_ASYMMETRY_PERCENT); else 0 (*outSign left
 * untouched -- the caller must not treat it as valid, and must not overwrite
 * any previously-learned polaritySign on a failed attempt).
 *
 * *outAsymmetric is set to 1 whenever the asymmetry check is specifically
 * what failed the attempt (both directions individually moved enough, but
 * too unevenly to trust) -- 0 otherwise, including when the failure was
 * plain no-motion. Lets the caller distinguish "disconnected/seized" from
 * "moves, but one direction is suspiciously weak" for diagnostics. */
int PolarityLearnEvaluate(int32_t movedForward, int32_t movedReverse,
                           int8_t *outSign, int *outAsymmetric);

#endif /* POLARITY_H */
