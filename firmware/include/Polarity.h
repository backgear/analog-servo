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

/* "Severely asymmetric" threshold: if the larger of the two directions'
   |movedCounts| exceeds this many times the smaller, flag it. Generous on
   purpose -- normal cogging/stiction variation between directions is
   expected and NOT itself a fault; this is for catching a direction that's
   drastically weaker than the other, e.g. a Hall-sequencing fault, not mild
   torque-ripple variation. Tune on the bench. */
#define POLARITY_LEARN_ASYMMETRY_RATIO 4

/* Returns 1 (learned; *outSign set to +1 or -1 from movedForward's
 * direction) only if BOTH |movedForward| and |movedReverse| are >=
 * POLARITY_LEARN_MIN_MOVEMENT_COUNTS AND the two magnitudes aren't severely
 * asymmetric (see POLARITY_LEARN_ASYMMETRY_RATIO); else 0 (*outSign left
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
