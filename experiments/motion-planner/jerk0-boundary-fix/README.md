# Keep phase endpoints on the right-hand side

A jerk-disabled velocity ramp can end without changing position or velocity,
but its acceleration jumps. The tick evaluator must advance the segment
index when stored elapsed time reaches the phase duration. Otherwise a
foreground prediction and the interrupt evaluator can disagree about which
acceleration belongs to the same handoff instant.

## The failing case

The L152 bench rejected a +60-count/tick, acceleration-250 retarget with
jerk disabled. The queue had identical position and velocity on both sides
of the handoff, but acceleration was 250000 versus 0 counts/s². Read-only
RAM captured the failed queue; the program bytes matched the locally built
firmware. No reset or halt was needed to collect that evidence.

The constant-acceleration phase lasts `.24` seconds. Just before the failed
handoff, its elapsed time is `.239` and the remaining interval is `.001`.
In binary double arithmetic:

```c
.001 < .24 - .239       /* true */
.239 + .001 == .24      /* also true */
```

Testing the subtraction chooses the within-phase path. Adding the tick then
stores elapsed exactly equal to duration, but leaves the old segment index
and acceleration. A prediction that crosses the endpoint instead returns
the zero-acceleration velocity tail. `MotionQueueTick()` correctly refuses
to install two references whose accelerations disagree.

## Fix and invariant

`MotionTick()` compares the accumulated elapsed value against the duration,
then stores that same value only if it is strictly inside the phase.
Equality advances to the next segment or the velocity tail. If subtraction
leaves a tiny negative remainder at that rounded boundary, it is clamped to
zero; time must never run backwards.

No time epsilon, relaxed continuity tolerance, jerk-zero exception in the
queue, or planner/backend change is involved. Position, velocity and
acceleration handoff checks are unchanged. No config layout changes.

The usual within-phase path still computes one subtraction, one addition
and one comparison. Boundary crossings also test the remaining interval
for a negative roundoff result. The matching L152 fast-path bench image
increased by 24 bytes; this is not a WCET measurement.

## Regression evidence

Two native tests cover the arithmetic endpoint in both directions and the
queue handoff reconstructed from the frozen state. An endpoint at p=0 also
makes any backwards coasting from the negative remainder observable rather
than rounding it away at a large absolute position.

Both tests fail before the change and pass after it. The original failing
1440-byte queue snapshot also replays successfully with the fixed evaluator:
zero handoff differences in p/v/a, slot flip accepted, then a stop at the
prepared endpoint. Velocity mode stays selected at zero; its position-only
`complete` flag is not used to decide whether it stopped.

Validation on 2026-11-27:

- 312 native tests pass with this branch's default planner configuration.
- The exact frozen-state counterfactual also passes ASan/UBSan.
- 310 tests pass in a separate copy of the existing bench build context,
  including its fast-peak/copy/extrema/centered-tolerance flags and existing
  test adjustments. The original dirty checkout was not changed.
- L152 and F103 applications build with default and existing bench flags.
- The pre-fix L152 bench source rebuilds byte-for-byte to the installed
  67592-byte image before adding this patch.
- Full 512 KiB flash and the config page were backed up. The new image was
  programmed and verified on the identified L152 with the drive powered
  off. Config page unchanged.
- Ten amplifier-off reference cases: ±60/A250/J0 retargets triggered near
  the ramp endpoint at four host offsets, plus two finite-jerk cases.
  **18255 contiguous telemetry frames, no fault, no missed frame, no torque
  request or encoder motion.** Torque min/max were both zero throughout
  enabled intervals. This exercises the MCU reference path, not tracking.
- Axis disabled afterward, commands neutralized at the reset encoder
  origin, pre-flash RAM tuning and normal torque limits restored and
  independently checked. No fault clear was issued in these tests.

**Not yet powered-motion validated after this patch.** An amplifier-off
reference test cannot establish servo stability or loaded performance.
All sweep gains remained virtual and were not written to the board.

Detailed binaries, logs, source/build context and the original queue live
outside this repo under
`/home/claude/bench-models/unnamed-l152-brushed-more-20261127/`.
The standalone native tests do not depend on that directory.
