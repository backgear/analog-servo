# Share limit-derived values once per plan

`ChangeVelocity`, `TransitionTime`, `RestPeak`, and `MovingPeak` use the same
acceleration and jerk limits, but repeated `a/j` divisions are expensive on M3.
A small per-plan context now shares `ramp = a/j` and `threshold = a*ramp` among
them. It preserves the existing binary64 calculations rather than substituting
multiplication by a rounded reciprocal.

The copied plan owns the context. Its limits do not change during preparation;
the next plan starts with an empty context. No persistent cache, configuration
layout, invalidation protocol, or public API is added. Initialization and reuse
are inside the timed `MotionPrepare` region, not moved into untimed setup.

## Measured win

The full 19-case workload, 256 samples each, saves **9.81% total modeled
cycles**, or **1.1087x speedup**, over the root-step/zero-integration planner.
These are simulated Cortex-M3 results, not bench-validated hardware timing.
The compiler/model configuration is GCC Arm 7.2.1, `-Os`, no LTO, software
double, one modeled flash wait state, and the same frozen ittybench sources.

| Metric | Before | Shared constants |
|---|---:|---:|
| Total modeled cycles | 191,022,106 | 172,287,476 |
| Total instructions | 134,476,125 | 117,914,069 |
| Candidate digest | 1239433121 | 1239433121 |

The saving is 18,734,630 modeled cycles and 16,562,056 instructions over
4,864 plans. Instructions fall by 12.32%. The fixture weights each case equally;
it is not an asserted production command mix.

| Case | Before cycles/call | After | Reduction |
|---|---:|---:|---:|
| rest-1 | 30,928.00 | 26,798.00 | 13.35% |
| rest-100 | 30,987.00 | 26,857.00 | 13.33% |
| rest-1000 | 35,628.00 | 31,504.00 | 11.58% |
| rest-accel-boundary | 30,913.00 | 26,783.00 | 13.36% |
| long-cruise | 23,958.00 | 21,888.00 | 8.64% |
| moving-500 | 54,106.00 | 48,435.00 | 10.48% |
| moving-1000 | 57,878.00 | 52,207.00 | 9.80% |
| moving-near-stop | 61,050.00 | 55,395.00 | 9.26% |
| inherited-acceleration | 57,718.00 | 52,042.00 | 9.83% |
| inherited-deceleration | 53,391.00 | 47,723.00 | 10.62% |
| reverse | 48,035.00 | 43,219.00 | 10.03% |
| inside-stop-distance | 46,122.00 | 40,592.00 | 11.99% |
| lowered-limits | 37,662.00 | 34,216.00 | 9.15% |
| large-offset | 31,060.00 | 26,930.00 | 13.30% |
| jerk-disabled | 15,717.00 | 15,719.00 | -0.01% |
| velocity-transition | 14,964.00 | 15,017.00 | -0.35% |
| pause | 17,849.00 | 17,901.00 | -0.29% |
| random-moving | 36,482.85 | 33,785.23 | 7.39% |
| random-short-retarget | 61,731.25 | 55,986.72 | 9.31% |

The three regressions are **2, 53, and 52 cycles**: those paths do not reuse the
constants enough to repay the context overhead. The other 16 cases improve by
7.39–13.36%. No-op and jerk-zero paths avoid the divisions, but still acquire
some frame/argument overhead.

Including the preceding root-step/zero-integration changes, the
[combined comparison](planner-numeric-all.json) is **11.82% fewer modeled
cycles** than `02f6932`'s bit-predicate planner, with every case improving.
The largest upper estimate falls to **71,591 cycles**, or **2.2372 ms** at
nominal 32 MHz. It is not a WCET bound.

## Initialize only when needed

`PrepareConstants` computes the two values on first use. Zero-dv and
jerk-disabled branches return before requesting them. The context's `ready`
flag starts at zero for each plan; the floating fields are never read before
initialization. All later users see the same limits and the same rounded
values.

The context is private to the preparation call graph. Two local preprocessor
macros remove its pointer argument entirely in the A/B-off build, rather than
changing the original helper signatures even when the feature is disabled.
`MOTION_PLAN_CONSTANTS` defaults to one; zero selects the uncached equations.

This is not a general reciprocal rewrite:

- `MovingPeak` still calculates its existing `1/a` once before its loop.
- Divisions such as `dv/a`, `magnitude/a`, and `fabs(acceleration)/j` retain
  ordinary division and its rounding.
- `2*a*ramp*ramp` in `RestPeak` keeps its original grouping. It is not replaced
  by `2*threshold*ramp`, which can differ on overflow and rounding boundaries.
- Root acceptance, bracket rules, position error budgets, range validation,
  and transactional publication are unchanged.

The price is a small stack context and pointer/ready checks. Lazy initialization
avoids unused divisions, not all overhead. The per-case results report that
cost rather than treating every command as a multi-use position plan.

## Validation

- Full 19-case, 256-sample comparison: all existing audits and replay/plugin
  checks pass; the cumulative candidate digest stays **1239433121**.
- All **396 native tests** pass with the optimizations enabled and disabled.
  Coverage includes live limit changes, jerk-zero switching, randomized moving
  states, invalid inputs, range extrema, and boundary continuity.
- The complete host operand/result stream and audit summaries are
  byte-identical to the uncached planner, not merely within tolerances.
- The zero-integration property check passes **496,608** inputs, including
  signed zeros, subnormals, extreme positive finite durations, and nonfinite
  coefficients. NaN payloads and fenv behavior are outside that check.
- All 11 runner tests, 11 operand-analysis checks, and 16 comparison-tool
  checks pass. Subset comparisons remain opt-in and retain digest/model/
  workload validation.
- L152 and F103 firmware builds pass. Relative to `02f6932`, the complete
  root/zero/constants change adds 160 flash bytes on each target: L152
  71,324 to 71,484 bytes; F103 58,656 to 58,816 bytes. Reported static RAM is
  unchanged. The local context uses stack, not static RAM.

## Reproduce

The baseline already includes the bit predicates, fused next-step guard, and
zero-coefficient integration. Disable only shared plan constants to isolate
this change:

```sh
python3 tools/motion_bench/run.py /tmp/constants-before.md \
  --build /tmp/constants-before --jobs 4 \
  --ittybench /tmp/softdouble-baseline/run-r6gqr3l2/source/ittybench \
  --define MOTION_PLAN_CONSTANTS=0

python3 tools/motion_bench/run.py /tmp/constants-after.md \
  --build /tmp/constants-after --jobs 4 \
  --ittybench /tmp/softdouble-baseline/run-r6gqr3l2/source/ittybench

perl tools/motion_bench/compare_runs.pl \
  --record /tmp/constants-comparison.json /tmp/constants-before /tmp/constants-after

perl tools/motion_bench/capture_append_operands.pl \
  --define MOTION_PLAN_CONSTANTS=0 /tmp/constants-before-operands
perl tools/motion_bench/capture_append_operands.pl /tmp/constants-after-operands
cmp /tmp/constants-before-operands/operands.tsv /tmp/constants-after-operands/operands.tsv
```

The [recorded comparison](plan-constants-all.json) includes source, harness,
ELF/trace/count/report hashes and per-case costs. Its baseline is the preceding
full root-step/zero-integration run. Fresh six-case controls reproduce those
baseline costs exactly. The earlier bit-predicate comparison and the isolated
root/zero comparison have their newer features explicitly disabled in their
reproduction commands.

Raw before artifacts remain at `/tmp/root-zero-all-both/run-io_03d7c/`.
Raw final artifacts remain at `/tmp/plan-constants-final/run-1s6_a33q/`. These temporary
files are not a durable artifact archive. The JSON record identifies the exact
measured sources and binaries; later edits can change instruction layout.
