# Share root-step checks and skip zero integration products

The planner saves **2.24% modeled cycles** by sharing the next-step bound checks
and avoiding products/divisions whose acceleration or jerk coefficient is zero.
All 19 cases improve, all existing audits pass, and the full-workload digest
stays **1239433121**. Both optimizations are enabled by default.

These are simulated Cortex-M3 results, not bench-validated hardware timing.
The comparison starts with the optimized bit predicates from `02f6932`; the
2.24% is additional to their earlier 11.41% saving, not a replacement for it.

## Results

Each variant runs all 19 shared cases and all 256 sample indices: 4,864 plans.
The compiler is GCC Arm 7.2.1, `-Os`, no LTO, software double, with the same
frozen ittybench model and one modeled flash wait state throughout.

| Variant | Total modeled cycles | Reduction | Instructions |
|---|---:|---:|---:|
| Bit-predicate baseline | 195,389,513 | — | 136,866,358 |
| Fused next-step check only | 194,380,213 | 0.52% | 136,329,766 |
| Zero-coefficient integration only | 192,031,406 | 1.72% | 135,012,717 |
| Both | 191,022,106 | **2.24%** | 134,476,125 |

The combined speedup is **1.0229x**. Savings are additive in these runs:
1,009,300 root-step cycles plus 3,358,107 integration cycles. This is an
observation about these builds, not an assumption for future changes.

Mean modeled cycles per planner call:

| Case | Before | Both | Root only reduction | Zero only reduction | Combined reduction |
|---|---:|---:|---:|---:|---:|
| rest-1 | 31,153.00 | 30,928.00 | 0.00% | 0.72% | 0.72% |
| rest-100 | 31,212.00 | 30,987.00 | 0.00% | 0.72% | 0.72% |
| rest-1000 | 36,338.00 | 35,628.00 | 0.00% | 1.95% | 1.95% |
| rest-accel-boundary | 31,138.00 | 30,913.00 | 0.00% | 0.72% | 0.72% |
| long-cruise | 25,034.00 | 23,958.00 | 0.00% | 4.30% | 4.30% |
| moving-500 | 55,562.00 | 54,106.00 | 1.12% | 1.50% | 2.62% |
| moving-1000 | 59,726.00 | 57,878.00 | 1.29% | 1.80% | 3.09% |
| moving-near-stop | 62,416.00 | 61,050.00 | 1.24% | 0.94% | 2.19% |
| inherited-acceleration | 59,169.00 | 57,718.00 | 1.05% | 1.40% | 2.45% |
| inherited-deceleration | 54,695.00 | 53,391.00 | 0.86% | 1.53% | 2.38% |
| reverse | 48,733.00 | 48,035.00 | 0.00% | 1.43% | 1.43% |
| inside-stop-distance | 46,696.00 | 46,122.00 | 0.00% | 1.23% | 1.23% |
| lowered-limits | 39,445.00 | 37,662.00 | 0.00% | 4.52% | 4.52% |
| large-offset | 31,285.00 | 31,060.00 | 0.00% | 0.72% | 0.72% |
| jerk-disabled | 16,556.00 | 15,717.00 | 0.00% | 5.07% | 5.07% |
| velocity-transition | 15,311.00 | 14,964.00 | 0.00% | 2.27% | 2.27% |
| pause | 17,962.00 | 17,849.00 | 0.01% | 0.62% | 0.63% |
| random-moving | 37,592.76 | 36,482.85 | 0.01% | 2.94% | 2.95% |
| random-short-retarget | 63,216.52 | 61,731.25 | 1.07% | 1.28% | 2.35% |

The initial three-case probe barely exercised the root-step opportunity:
`long-cruise` and `inside-stop-distance` showed no root-only gain, and
`random-moving` improved only 0.01%. The full workload exposes the 1.1–1.3%
root-only gains in several moving-start cases. Do not extrapolate from the
cheap cruise/reversal paths to peak-search-heavy paths.

The largest combined upper estimate is **77,491 modeled cycles**, or
**2.4216 ms** at nominal 32 MHz, versus 78,890 cycles before. It is not a WCET
bound. These equally sampled cases do not assert a production command mix.

## One decoded next step, not a root framework

The original guard asks three related questions:

```c
!isfinite(next) || next <= lo || hi <= next
```

`MotionF64FiniteInside` reads each representation once. If both bounds are
nonnegative finite encodings, their raw unsigned words already preserve numeric
order. Two strict comparisons reject out-of-bracket values, negative values,
and nonfinite candidates. No general sortable key is needed on that path.

Negative bounds, negative zero bounds, and nonfinite bounds use the existing
general predicates. The complete contract is deliberately the original guard's
negation: `isfinite(next) && !(next <= lo) && !(hi <= next)`. In particular,
unordered bounds retain the original behavior; they are not silently changed
into a new rejection rule. Candidate signed zeros and subnormals are covered.
The existing predicate contract still excludes signaling-NaN exception flags.

`MovingPeak` uses the result only to decide whether to take its midpoint. Its
residual acceptance, progress rule, bracket updates, midpoint arithmetic,
stagnation check, final distance check, and iteration limit are unchanged.
There is no decoded-value cache or generic root-solver framework.

## Zero products: remove work before it reaches the adder

Append accepts a duration only after establishing **finite `t > 0`**. Suppose
acceleration is signed zero. The left-associated terms `a*t`, `a*t*t/2` produce
that same signed zero. The corresponding jerk terms have the same property
when jerk is signed zero. `IntegrateAppend` copies those zeros instead of
performing the products and divisions.

Nonzero terms keep exactly the original grouping, including shared `a*t`,
`j*t`, and `j*t*t` intermediates. All six additions remain ordinary binary64
addition. There is no approximate packing, quantization, cancellation threshold,
or custom zero-addition result. Tick and interior-extrema integration retain
the ordinary integrator.

Do not replace the products with a precomputed `t*t` or `t*t*t`: those powers
can overflow even when an original zero-coefficient left-associated expression
stays zero. The shortcut needs no assumption that the other coefficients are
finite, and does not turn an earlier failed range check into a precondition.

## Validation

- All three full variants pass every workload audit and replay/plugin match.
- Every full-workload digest matches the baseline.
- All **396 native tests** pass with both features enabled.
- The new bound predicate is compared with C on 4,096 special-value triples
  and 100,000 random triples, plus neighbors of each random bound.
- `check_zero_integration.pl` checks the actual private integrator against the
  unchanged ordinary integrator on **496,608** inputs. Coverage includes signed
  zeros, subnormals, large and tiny positive finite durations, overflow,
  infinities, and NaNs. Finite/infinite results are bit-exact; NaNs are compared
  by classification, not payload, and fenv behavior is outside this check.
- The complete native operand/result stream and audit summaries are
  byte-identical with both optimizations enabled and disabled.

## Reproduce

Both switches default to one. Disable shared per-plan constants in both builds
to isolate these two changes. Freeze the harness and disable both switches
explicitly for a new baseline, then enable each separately and together:

```sh
python3 tools/motion_bench/run.py /tmp/root-zero-before.md \
  --build /tmp/root-zero-before-full --jobs 4 \
  --ittybench /tmp/softdouble-baseline/run-r6gqr3l2/source/ittybench \
  --define MOTION_FUSED_NEXT_STEP=0 --define MOTION_ZERO_INTEGRATE=0 \
  --define MOTION_PLAN_CONSTANTS=0

python3 tools/motion_bench/run.py /tmp/root-zero-after.md \
  --build /tmp/root-zero-after-full --jobs 4 \
  --ittybench /tmp/softdouble-baseline/run-r6gqr3l2/source/ittybench \
  --define MOTION_PLAN_CONSTANTS=0

perl tools/motion_bench/compare_runs.pl \
  /tmp/root-zero-before-full /tmp/root-zero-after-full
perl tools/motion_bench/check_zero_integration.pl
```

For a host-only A/B operand capture, use `capture_append_operands.pl` with the
same two `--define` arguments. Timed QEMU runs never print operands. The capture
fails on existing workload audits rather than changing their thresholds.

The recorded baseline is the preceding full bit-predicate run. A fresh
three-case baseline reproduced its costs exactly before the experiments. The
measured candidates use explicit definitions against source with opt-in
defaults; current defaults with `MOTION_PLAN_CONSTANTS=0` select those same code
paths. Source/ELF hashes
identify the exact measured artifacts, not an assertion that later source
edits leave every address unchanged.

Full per-case costs, manifests, source/model hashes, and artifact hashes:

- [Root only](root-zero-root.json): `/tmp/root-zero-all-root/run-3j3kszgi/`.
- [Zero integration only](root-zero-zero.json):
  `/tmp/root-zero-all-zero/run-mndv6mn0/`.
- [Combined](root-zero-both.json): `/tmp/root-zero-all-both/run-io_03d7c/`.

These temporary directories contain the raw ELFs, PC traces, counts and
flamegraphs. The JSON records are durable provenance, not an archive of the
large temporary artifacts.
