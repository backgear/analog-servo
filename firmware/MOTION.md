# Prepare motion outside the control interrupt

The planner turns position moves and live velocity commands into a continuous
position/velocity/acceleration reference. The nominal 1 kHz control interrupt
evaluates that reference and commands torque; it does not solve a new trajectory.
**Control integration is simulated and host-tested, not yet motion-bench-validated.**
The CPU-only planner measurements below do not validate control or USB scheduling.

## Handoff

Suppose a new command arrives while the old reference is moving. Foreground takes
a snapshot, predicts the old reference at a future cycle timestamp, and prepares
a replacement from that state. The default `MOTION_HANDOFF_LEAD_MS` is **10 ms**.
The ISR keeps evaluating the old plan until that timestamp, then adopts the new
buffer. Retargeting does not rebase to measured motor position or jump p/v/a.
Explicit enable/rebase operations are separate, permitted discontinuities.

Two slots keep adoption small: the ISR changes the active slot instead of copying
a whole trajectory. Snapshot and publication still mask interrupts and copy a
plan; this is not a claim of zero lock cost. Root evaluation and trajectory search
run outside those critical sections. Generation checks reject superseded work;
late work is counted and retried from a fresh snapshot. Monitor `diag.motion_late_plans`
and the plan/evaluation cycle diagnostics under real control and USB load.

The lead adds command latency. It is time available for preparation, not a hard
execution-time guarantee. The [L152 CPU bench](../benchmarks/l152-hardware.md)
measured a **2.7371 ms** maximum at the rated 32 MHz, before the integer-bit
range-check, comparison, root-step, and zero-integration optimizations. Those
changes are not yet bench-validated. The
[QEMU report](../benchmarks/motion-qemu.md) runs the current optimized planner
through the same 19 cases, all 256 sample indices, and audits: 4,864 plans per
run. It uses the firmware compiler, no LTO, and one modeled flash wait state.
Its largest upper estimate is **2.4216 ms**, not a proven worst-case bound.
The [predicate comparison](../benchmarks/softdouble-all-scenarios.md) records
11.41% fewer total modeled cycles across all 19 cases with unchanged digests.
Relative to those bit-predicate builds, the
[root-step and zero-integration changes](../benchmarks/root-zero-integration.md)
reduce total modeled cycles by another 2.24%, again with unchanged digests.
The [hardware source manifest](../benchmarks/l152-bench-manifest.json) records
the sources and output digests for the earlier hardware measurements. Each
ittybench run records its own source hashes and digests. Use
`--compare-baseline` to include the original solver for a paired hardware
comparison.

The measured maximum leaves about 3.65 times isolated compute headroom against
the 10 ms lead. Neither bench includes the full foreground poll, interrupt
interference, or USB traffic. Measure late plans and scheduling jitter under
that load before treating this as operational margin. Regenerate the reports
with `python3 tools/motion_bench/run.py` and `tools/l152_benchmark_report.py`;
[`tools/README-l152-benchmark.md`](../tools/README-l152-benchmark.md) describes the
workload, physical amplifier inhibit, and recovery steps.

## Solver and numerical checks

The planner neutralizes inherited acceleration, then solves a moving-start leg.
It stops/reverses when heading away or when the remaining distance is too short;
it is not a time-optimal general boundary-value solver. Reduced limits recover
rather than clip instantaneous velocity or acceleration. Zero jerk means
unbounded jerk, with explicit acceleration changes at phase boundaries.

Rest starts use closed forms. Moving starts use bracketed Newton steps with
bisection safeguards, aiming inside the existing distance tolerance. Periodic
midpoints remain a safeguard for poor progress, not a disruption of a converging
Newton sequence. A small
positive distance shortfall becomes a coast segment instead of a position jump.
The default distance tolerance remains **1e-6 counts**, with a floating-point
scale term. The experimental one-count tolerance and Q8 peak shortcut are not
enabled in the production defaults; native oracle comparisons retain their
velocity and acceleration checks.

`MotionRoots.c` seeds square/cube roots on the integer unit, then refines in
software double. It handles zero, subnormal, negative cube-root, and nonfinite
inputs; it is not a correctly-rounded libm replacement. Native tests sweep all
normal exponents, subnormals, extremes, and special values against libm, and test
trajectories against an independent bisection oracle. These checks do not prove
all possible inputs. Exact integer roots remain in `IntSqrt.c` for RLS.

## Sources of the ideas

[g2](https://github.com/synthetos/g2) influenced the planner architecture, the
double-buffer handoff, Newton rather than pure bisection, and absorbing solver
shortfall with a coast/cruise. Its
[`plan_zoid.cpp`](https://github.com/synthetos/g2/blob/edge/g2core/plan_zoid.cpp)
`_get_meet_velocity` is the relevant Newton/shortfall reference. Our brackets,
acceleration handling, precision policy, and fallback paths are local choices.

This is a closed-loop torque servo, not g2's step generation: it accepts both
planned moves and live/unplanned commands, evaluates a reference at nominal
1 kHz, and has no planner DDS or step-pulse generator. Expensive queued planning
currently belongs to foreground, not the control interrupt.

The integer arithmetic references are H. S. Warren, *Hacker's Delight*, 2nd ed.,
chapters 10–11, [square-root methods](https://en.wikipedia.org/wiki/Methods_of_computing_square_roots),
[cube-root methods](https://en.wikipedia.org/wiki/Cube_root#Numerical_methods),
and [arithmetic shift versus division](https://en.wikipedia.org/wiki/Arithmetic_shift).
These are arithmetic references, not ideas attributed to g2.

## Build policy

The planner fits the 64 KiB F103 build without LTO; it does not need a new
`FLASH_IS_SCARCE` exclusion. Existing scarce-flash exclusions still apply to
autotune/RLS, UART CLI, and excitation; the 128 KiB build retains those features.
A build/size check is not hardware validation. The generated report and native
regressions should accompany changes to arithmetic or scheduling policy.
