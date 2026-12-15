# Soft-double predicates reduce total modeled planner cost by 11.41%

The implemented predicates use **11.41% fewer modeled cycles** across the full
19-case workload: **1.1288x speedup**, or 12.88% greater modeled throughput.
Every case improved. These are **simulated CPU results, not bench-validated
hardware timing, physical motion validation, or WCET bounds**.

The comparison starts with the optimized planner, including `067b2ea`'s
integer-bit position range checks and optimized roots. It does not compare
against the frozen original bisection solver.

## Aggregate result

Each case contributes 256 planner calls, for 4,864 calls in each run. Summing
those measured calls gives:

| Metric | Conventional predicates | Bit predicates | Change |
|---|---:|---:|---:|
| Modeled point-estimate cycles | 220,561,377 | 195,389,513 | 11.41% fewer |
| Instructions | 152,896,912 | 136,866,358 | 10.48% fewer |
| Full-workload candidate digest | 1239433121 | 1239433121 | Unchanged |

The saving is 25,171,864 modeled cycles over the complete workload. Speedup is
`before / after`, not the sum or unweighted mean of helper percentages. These
19 equally sampled scenarios are an experimental workload, not an asserted
production command-frequency distribution.

## Per-case result

Mean modeled cycles per planner call:

| Case | Before | After | Reduction |
|---|---:|---:|---:|
| rest-1 | 34,875.00 | 31,153.00 | 10.67% |
| rest-100 | 34,945.00 | 31,212.00 | 10.68% |
| rest-1000 | 41,096.00 | 36,338.00 | 11.58% |
| rest-accel-boundary | 34,805.00 | 31,138.00 | 10.54% |
| long-cruise | 29,188.00 | 25,034.00 | 14.23% |
| moving-500 | 61,688.00 | 55,562.00 | 9.93% |
| moving-1000 | 66,364.00 | 59,726.00 | 10.00% |
| moving-near-stop | 68,585.00 | 62,416.00 | 8.99% |
| inherited-acceleration | 65,854.00 | 59,169.00 | 10.15% |
| inherited-deceleration | 61,119.00 | 54,695.00 | 10.51% |
| reverse | 55,539.00 | 48,733.00 | 12.25% |
| inside-stop-distance | 53,013.00 | 46,696.00 | 11.92% |
| lowered-limits | 48,230.00 | 39,445.00 | 18.21% |
| large-offset | 35,007.00 | 31,285.00 | 10.63% |
| jerk-disabled | 19,324.00 | 16,556.00 | 14.32% |
| velocity-transition | 17,878.00 | 15,311.00 | 14.36% |
| pause | 20,237.00 | 17,962.00 | 11.24% |
| random-moving | 43,836.44 | 37,592.76 | 14.24% |
| random-short-retarget | 69,984.44 | 63,216.52 | 9.67% |

The largest upper estimate in the after run is 78,890 cycles, or 2.4653 ms at
nominal 32 MHz. This is a model output, not a real-time guarantee.

## Implementation and contract

`SoftDoublePredicates.h` provides finite and zero classification, same-weak-sign
tests, ordered less-than/less-or-equal/equality, and specialized zero-bound
predicates. `MotionReference.c` uses them in preparation-time branch decisions;
`MotionRoots.c` reuses the square-root input bits for its zero test.

Two-operand ordering uses unsigned sortable keys after rejecting NaNs. Signed
zeros compare equal, including in inclusive comparisons. Infinities keep their
ordinary order. Common zero-bound predicates use magnitude/sign tests instead
of constructing two keys. No compiler-runtime symbols are replaced. There is
no finite-only precondition on the new comparisons, so overflowed intermediate
values and infinite root-search sentinels retain the original branch results.

The helpers preserve predicate return values, not signaling-NaN exception
flags. The supported storage contract is IEEE binary64 with matching integer
and floating word order. Existing native and ARM targets meet that contract;
the code does not claim support for arbitrary exotic double layouts. The
planner arithmetic, range checks, bracket/error budgets, and transactional
publication are unchanged. Public validation and several unrelated library
comparisons still use their existing C implementations.

The four `MOTION_BIT_*` switches are enabled by default and retained for A/B
measurement. They do not select a different trajectory solver. The before run
sets all four to zero; the after run uses the current defaults.

## Reproduction and provenance

Both complete runs use GCC Arm 7.2.1, `-Os`, no LTO, Cortex-M3 software double,
one modeled flash wait state, and the same frozen ittybench harness sources.
The path to the first probe's harness snapshot was passed explicitly to avoid
mixing concurrent upstream changes. Each run also preserves firmware sources,
its own harness snapshot, per-case ELFs, PC traces, replay JSON, and flamegraphs.

```sh
python3 tools/motion_bench/run.py /tmp/softdouble-all-before.md \
  --build /tmp/softdouble-all-before --jobs 4 \
  --ittybench /tmp/softdouble-baseline/run-r6gqr3l2/source/ittybench \
  --define MOTION_BIT_CLASSIFY=0 --define MOTION_BIT_WEAK_SIGN=0 \
  --define MOTION_BIT_ROOT_ZERO=0 --define MOTION_BIT_COMPARE=0 \
  --define MOTION_FUSED_NEXT_STEP=0 --define MOTION_ZERO_INTEGRATE=0 \
  --define MOTION_PLAN_CONSTANTS=0

python3 tools/motion_bench/run.py /tmp/softdouble-all-specialized.md \
  --build /tmp/softdouble-all-specialized --jobs 4 \
  --ittybench /tmp/softdouble-baseline/run-r6gqr3l2/source/ittybench \
  --define MOTION_FUSED_NEXT_STEP=0 --define MOTION_ZERO_INTEGRATE=0 \
  --define MOTION_PLAN_CONSTANTS=0

perl tools/motion_bench/compare_runs.pl \
  --record benchmarks/softdouble-all-scenarios.json \
  /tmp/softdouble-all-before /tmp/softdouble-all-specialized
```

The commands isolate this predicate A/B configuration with the current source;
newer root-step, zero-integration, and shared-constant changes are disabled
in both builds. The
recorded before run used the preceding source snapshot with the same four
switches disabled. Source/ELF hashes in the record identify the exact measured
bytes; later source edits can change instruction layout and modeled counts.

[The result record](softdouble-all-scenarios.json) contains both manifests,
source/harness hashes, per-case artifact hashes, and count summaries. Raw
artifacts remain locally at:

- Before: `/tmp/softdouble-all-before/run-zorqtsve/`
- After: `/tmp/softdouble-all-specialized/run-dx5eeqkl/`

Each directory has `<case>.html` and `<case>.pcs`. These `/tmp` directories are
not a durable artifact store. The updated [QEMU report](motion-qemu.md) records
the after run's absolute model estimates and input/manifest hashes.

## Validation

- All 19 cases, all 256 sample indices, both builds: untimed audits pass;
  every trace replay matches plugin JSON byte for byte.
- Full-workload candidate digest matches between builds.
- All **395 native tests** pass with the new defaults.
- All 24 motion tests and three scalar-predicate tests also pass with the four
  switches disabled. Scalar tests cover special-value pairs, adjacent values,
  and 100,000 random pairs plus zero-paired checks.
- All 11 workload/runner tests pass.
- NUCLEO-L152RE and F103 firmware builds succeed.

Hardware DWT comparison and control/USB-load checks remain outstanding. Do not
turn these model savings into an operational headroom claim without them.

## Rerun on ittybench `0ec30de` (2026-12-14)

All 19 cases, `cortex-m3-system-fetch-v1`, GCC Arm 7.2.1. Digest 1239433121 in
every run. Modeled, not measured on hardware.

| Build | Cycles, 1 wait state | Cycles, 2 wait states |
|---|---:|---:|
| Before | 220,351,033 | 270,521,459 |
| Bit predicates | 195,389,513 | |
| Plus root step and zero integration | 191,022,106 | |
| Plus plan constants | 172,287,476 (21.81% fewer) | 209,484,820 (22.56% fewer) |

The three "after" totals at one wait state match the earlier runs exactly.
