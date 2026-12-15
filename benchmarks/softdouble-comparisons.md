# Reduce comparison cost without changing planner arithmetic

Small bit predicates reduced modeled planner cycles by **10.12%** on
`random-moving` and **7.36%** on `inside-stop-distance`. This is enough to
justify a narrow patch, not a general soft-double replacement. These are
**simulated Cortex-M3 CPU experiments, not bench-validated timing or motion**.
This report records the initial opt-in probes. The implemented helpers are
now enabled by default; see [all-scenario results](softdouble-all-scenarios.md)
for the complete workload comparison, including ordered comparisons.

## What was measured

The starting point is commit `067b2ea`, including the optimized root helpers
and the exact integer-bit `MotionSampleInRange` implementation. The frozen
original solver was **not** run. The handoff's 20.24% figure describes an older
example that still had soft-double checks in `InRange`; it is not the remaining
opportunity in this checkout.

The runner now accepts named cases. The actual case name is
`inside-stop-distance`, not `inside-stop-idistance`.

Each measured case runs all 256 sample indices with the existing untimed
continuity/finite/jerk audits. Collection and replay use GCC Arm 7.2.1 and its
binutils on PATH, Cortex-M3 software float, `-Os`, no LTO, one modeled flash
wait state, and nominal 32 MHz. No fast-math flags or ABI overrides were used.
All seven runs use byte-identical ittybench harness sources, copied from the
first run's snapshot for subsequent runs.

[Recorded results](softdouble-comparisons.json) contain source, harness, ELF,
trace, count-JSON and HTML hashes, compiler definitions, case indices, output
digests, summary counts, and comparison attribution. Large raw artifacts remain
in the local `/tmp/softdouble-*` directories; those directories are temporary,
not a durable artifact store. The manifests record their exact paths.

## Narrow probes

The probes do not replace ordered comparisons or change trajectory arithmetic:

- `MOTION_BIT_CLASSIFY=1`: replace only `Append`'s finite-duration check and
  `MovingPeak`'s finite-next-step check. Position validation remains unchanged.
- `MOTION_BIT_WEAK_SIGN=1`: replace `Append`'s two compound same-weak-sign
  predicates with bit tests. Either zero matches either sign; any NaN rejects;
  infinities retain the original C predicate's result. This does **not** assume
  the integrated next state is finite, or remove its later range validation.
- `MOTION_BIT_ROOT_ZERO=1`: reuse `MotionSqrt`'s already-loaded magnitude bits
  instead of calling a soft-double equality helper to test zero.

The first two use experimental scalar helpers in `SoftDoublePredicates.h`.
Their return values match the original predicates, but integer tests do not
reproduce signaling-NaN floating-exception flags. The target storage contract
is IEEE binary64 with matching floating/integer word order. Format assertions
check size/radix/precision/exponent; they do not prove exotic storage layouts.
This is deliberately not an unrestricted libc replacement.

## Results

Mean whole-planner costs per sample, not isolated helper costs:

| `random-moving` variant | Instructions | Modeled cycles | Cycle reduction | ELF text bytes |
|---|---:|---:|---:|---:|
| Current optimized planner | 29,900.69 | 43,836.81 | — | 12,628 |
| Classification only | 29,307.50 | 42,977.61 | 1.96% | 12,572 |
| Same-weak-sign only | 27,988.03 | 40,489.84 | 7.64% | 12,612 |
| Root zero only | 29,796.65 | 43,660.85 | 0.40% | 12,628 |
| All three | 27,290.80 | 39,398.47 | **10.12%** | 12,556 |

The combined change saves about 0.139 modeled milliseconds per `random-moving`
plan at 32 MHz. Its largest upper estimate falls from 75,013 to 68,235 cycles.
These upper estimates are not WCET bounds.

A second case checks that the result is not specific to randomized moving
starts:

| `inside-stop-distance` variant | Instructions | Modeled cycles | Cycle reduction | ELF text bytes |
|---|---:|---:|---:|---:|
| Current optimized planner | 37,419 | 53,014 | — | 12,380 |
| All three | 35,121 | 49,113 | **7.36%** | 12,308 |

Its largest upper estimate falls from 56,643 to 52,376 cycles. ELF text includes
the fixture, untimed audits, and libraries; it is not a production firmware
size comparison. Code layout can change flash-fetch estimates, so separate
probe savings need not add exactly.

Every trace replay matches its plugin JSON byte for byte. The candidate digest
is unchanged across all five `random-moving` variants (`1059038009`) and both
stop-distance variants (`323755461`). These are **case-local** digests, not the
full 19-case hardware digest.

## Remaining comparison cost

The baseline `random-moving` flamegraph contains 1,864,202 modeled cycles in
outermost comparison-helper chains: **16.61%** of the 11,222,223 total cycles,
with 28,878 outermost calls. A nested helper is counted only once; adding all
`__aeabi_*cmp*` widths would double-count their callees. Reproduce this
accounting with the readable Perl script:

```sh
perl tools/motion_bench/comparison_costs.pl \
  /tmp/softdouble-baseline/run-r6gqr3l2/random-moving.html \
  /tmp/softdouble-combined/run-uljun6a4/random-moving.html
```

| Immediate non-comparison caller | Comparison cycles | Calls |
|---|---:|---:|
| `Append` | 1,222,245 | 19,575 |
| `ChangeVelocity` | 206,038 | 2,979 |
| `Plan` | 195,251 | 2,780 |
| `TransitionTime` | 125,265 | 1,877 |
| `CheckTime.isra.1` | 42,406 | 607 |
| `MotionSqrt` | 41,242 | 635 |
| `fmax` | 30,975 | 413 |
| `fmin` | 520 | 8 |
| `MotionCbrt` | 260 | 4 |

After the combined probes, 791,202 comparison cycles remain: **7.84%** of the
new total. That is an accounting ceiling, not another 7.84% promised saving:
replacement predicates also execute instructions. Inlining affects caller
attribution; a `Plan` frame can contain predicates from several source helpers.

GCC 7.2.1 inlines the experimental scalar operations. Inspection of the
combined `Append` and `MotionSqrt` disassembly found no representation-copy
`memcpy` calls. Ordinary arithmetic and unrelated comparison calls remain;
there is no claim that the planner is integer-only.

## Does this need more design?

**Not a broad redesign before the next narrow patch.** The largest measured
win is a fused predicate with exact result semantics, not a general ordering
library. Keep the existing range adapter separate and promote the leaf changes
only after validation. Do not add an unused decoded-value cache, root framework,
or ABI replacement merely to support these three sites.

Before promoting the narrow patch:

1. Decide whether supported targets explicitly exclude trapping/fenv-sensitive
   signaling-NaN use. Preserve NaN rejection and signed-zero results regardless.
2. Choose whether these few scalar operations belong in a small project header
   or adjacent to their callers. Keep unsupported representation handling
   explicit; provide a C fallback if portability beyond the current ARM/native
   targets is required. Do not impose a bit path on a hardware-double target
   without measuring it.
3. Run all 19 QEMU cases and verify unchanged full-workload digests. The present
   QEMU experiment covers two cases, not the complete workload.
4. Measure actual L152 DWT timings and production text size before claiming
   hardware speed or real-time margin.

**General finite-only ordering does need more design.** In particular:

- Finite public inputs do not prove finite intermediate integrations or root
  steps. A failed range check currently sets an error and continues some
  computation; it does not establish a finite precondition for later branches.
- Residual/progress sentinels include infinity. Preserve unordered behavior,
  bracket safeguards, stagnation handling, and the position error budget.
- Zero needs canonicalization in sortable-key comparisons. A sign-bit test is
  not `x < 0`; `-0` and NaN cases are easy to mishandle.
- Benchmark specialized zero/constant-bound predicates before paying to build
  two general sortable keys or a three-way result that a caller does not need.
- `fmin`/`fmax`, ABI result/flag conventions, and global runtime replacements
  are separate contracts, not follow-on mechanical substitutions.

A reasonable expectation is **roughly 7–10% fewer modeled cycles on these two
cases from the narrow predicates**, not a planner-wide 20% speedup. The remaining
ordering opportunity is smaller and should be justified site by site.

## Reproduce

Run from this worktree. A selected-case run defaults to `<build>/report.md`,
leaving the published full-workload report untouched:

```sh
python3 tools/motion_bench/run.py --case random-moving \
  --build /tmp/new-softdouble-before --jobs 1 \
  --define MOTION_BIT_CLASSIFY=0 --define MOTION_BIT_WEAK_SIGN=0 \
  --define MOTION_BIT_ROOT_ZERO=0 --define MOTION_BIT_COMPARE=0 \
  --define MOTION_FUSED_NEXT_STEP=0 --define MOTION_ZERO_INTEGRATE=0 \
  --define MOTION_PLAN_CONSTANTS=0

# Point --ittybench at the before run's source/ittybench directory to freeze
# the same harness version while the external checkout is being improved.
python3 tools/motion_bench/run.py --case random-moving \
  --build /tmp/new-softdouble-after --jobs 1 \
  --ittybench /tmp/new-softdouble-before/run-REPLACE/source/ittybench \
  --define MOTION_BIT_CLASSIFY=1 \
  --define MOTION_BIT_WEAK_SIGN=1 \
  --define MOTION_BIT_ROOT_ZERO=1 --define MOTION_BIT_COMPARE=0 \
  --define MOTION_FUSED_NEXT_STEP=0 --define MOTION_ZERO_INTEGRATE=0 \
  --define MOTION_PLAN_CONSTANTS=0
```

These commands disable ordered bit comparisons and the newer root-step,
zero-integration, and shared-constant optimizations to isolate the three initial
probes.
Repeat with `--case inside-stop-distance` for the second measured workload.
The default runner still measures the optimized planner only; none of these
switches selects the frozen original solver.

## Tests performed

- Native scalar tests: all pairs of 18 special encodings, including signed
  zeros, smallest/largest subnormals, normal limits, infinities, and quiet and
  signaling NaNs of both signs; 100,000 random pairs plus zero-paired checks.
- All 24 native motion tests with the experiments disabled and enabled,
  including existing randomized trajectory/oracle and invalid-input checks.
- Both scalar tests also pass with all three experimental switches enabled.
- All 11 workload/runner tests pass, including named-case validation,
  experiment-definition validation, digest continuity, and bounded replay.

The combined native tests used `/tmp/softdouble-platformio.ini`, extending
`env:native` as `native-softdouble` with the three `-D ...=1` flags appended to
`${env:native.build_flags}`. No MCU build or hardware timing run was performed
for these soft-double experiments.
