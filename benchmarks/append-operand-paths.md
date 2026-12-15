# Append operands expose exact shortcuts, but the first one saves only 0.38%

Printing the actual operands found a reliable narrow path: **99.85% of
acceleration additions have a zero operand or cancel exactly**. An
exact-result shortcut experiment at that site reduces total modeled planner cycles by
only **0.38%** over all 19 cases. The standard adder already handles these
cases relatively cheaply. High hit rate is not the same as high cycle savings.

These are **host operand observations and simulated M3 timing**, not
bench-validated hardware measurements. Production integration retains ordinary
binary64 arithmetic. The small measured gain does not justify another
production arithmetic path.

## Capture the real inputs

`MOTION_TRACE_APPEND_ADDS=1` prints the two operands and result at each of the
six additions in Append's main state integration. Each record contains:

- Case, sample index, and addition-site tag.
- Exact binary64 operand/result bits, as hexadecimal integers.
- Both operands printed with 17 significant decimal digits for inspection.

This does not trace root-search additions or the separate interior-extrema
integration. The source rejects tracing in non-native builds. Printing never
runs inside the timed QEMU experiments.

```sh
perl tools/motion_bench/capture_append_operands.pl /tmp/append-operands
perl tools/motion_bench/append_operand_paths.pl \
  --json benchmarks/append-operand-paths.json \
  /tmp/append-operands/operands.tsv

# Focus the same captured data on the case currently under inspection:
perl tools/motion_bench/append_operand_paths.pl --case long-cruise \
  /tmp/append-operands/operands.tsv
```

The host build uses `-O2 -fno-fast-math -ffp-contract=off`. The exact run captures
**178,122 additions**: 29,687 at each of six sites, across all 19 shared cases
and all 256 sample indices. These are native operand distributions; do not
assume every last operand bit must match a different compiler/libm target.

The analyzer reads raw binary64 words, not the rounded decimal strings. Its
exclusive classification order is zero, exact cancellation, identical normal
operands whose doubling stays normal and finite, signed 32-bit integers,
Q24.8, Q16.16, and general. Grid paths require both operands and their sum to
fit exactly; nothing is rounded onto the grid. The identical-operand case
needs only an exponent increment and does not need fixed-point conversion.

## Distribution

| Exclusive class | Calls | Share |
|---|---:|---:|
| At least one zero, both finite | 71,148 | 39.94% |
| Exact opposite-value cancellation | 17,606 | 9.88% |
| Identical normal operands, finite doubling | 4,964 | 2.79% |
| Signed int32 inputs and sum | 13,133 | 7.37% |
| Additional exact Q24.8 pairs | 1,588 | 0.89% |
| Additional exact Q16.16 pairs | 0 | 0.00% |
| General | 69,683 | 39.12% |

The Q24.8 and Q16.16 counts are additional coverage after the preceding
classes, not a claim that no integer or zero fits those formats. The complete
[site/case tables](append-operand-paths-table.md) and
[machine-readable counts/examples](append-operand-paths.json) retain the detail
and input-trace SHA-256.

The sites differ sharply:

- `a.accumulate` (`a + j*t`): 17,763 zero pairs, 11,879 exact cancellations,
  and only 45 general pairs. The two trivial cases cover **99.85%**.
- `p.accumulate`: **81.89% general**, even after allowing exact doubling,
  integers, and both Q formats. This is not a useful general Q-format target.
- `p.v+a`: 7.93% identical operands and 9.17% exact cancellations, but 32.29%
  still general. Some integer-grid opportunities concentrate here.
- `v.accumulate`: 47.62% general. It is less suitable for unconditional
  one-word arithmetic than the acceleration site.

Examples matter more than the label "small number":

```text
p.accumulate:  0.083333333333333329 + 0.41666666666666669
p.delta+j:    0.5 + -0.083333333333333329
v.a+j:        36.840314986403868 + -18.420157493201934
```

These operands are not exact Q24.8/Q16.16 values. The remaining acceleration
pairs include:

```text
-29807 + 29806.999999999996
```

That is nearly cancellation, not exact cancellation. Returning zero would
change the result. The prototype deliberately keeps the slow path for it.

Among nonzero normal pairs, exponent gaps of 0–4 dominate (91,523 of 106,974).
Only 512 have gaps at least 55, where the general adder can return the larger
operand under default rounding. That path is already present in libgcc.

## Measure an acceleration-only shortcut

The timing experiment substitutes an exact-result shortcut only for `a += j*t`.
The other five state-integration additions remain ordinary binary64 additions.
The shortcut returns the other finite operand for a zero input, returns the
correct signed zero for two zero inputs, and returns positive zero for exact
finite cancellation. Nonfinite operands and all other pairs use `a+b`.
Default round-to-nearest signed-zero semantics are assumed.

The experiment's host trace is **byte-identical** to the ordinary-addition
trace, including operand/result bits. Audit summaries are also identical.
The point is to measure the benefit of detecting these cases at the call site,
not to quantize inputs or relax continuity tolerances.

## Actual timing: modest, not a major speedup

Using the same GCC Arm 7.2.1, `-Os`, no LTO, frozen ittybench model, one flash
wait state, and optimized planner as the comparison-helper experiment:

| Workload | Before modeled cycles/call | With shortcut | Reduction |
|---|---:|---:|---:|
| long-cruise | 25,034.00 | 24,832.00 | 0.81% |
| large-offset | 31,285.00 | 31,200.00 | 0.27% |
| random-moving | 37,592.76 | 37,368.66 | 0.60% |

The complete 19-case, 4,864-plan run gives:

| Metric | Before | With shortcut |
|---|---:|---:|
| Total modeled cycles | 195,389,513 | 194,654,551 |
| Total instructions | 136,866,358 | 136,344,601 |
| Candidate digest | 1239433121 | 1239433121 |

That is **0.38% fewer cycles**, or **1.0038x speedup**. Every case improves in
this model, by 0.22–0.92%. All audits and replay/plugin checks pass. All 24
native motion tests also pass in the experiment. The Perl classification
fixture has 11 passing checks.

[Full timing provenance](append-aadd-scenarios.json) records source, model,
ELF/trace/count/report hashes and all per-case costs. The before run is the
previous full optimized-predicate run; a fresh three-case baseline reproduced
its long-cruise, large-offset, and random-moving counts exactly.

Local after flamegraphs are under `/tmp/append-aadd-all/run-ea6qd_q3/`.
Native raw operands are under `/tmp/append-operands/`; a fresh exact-shortcut
capture is under `/tmp/append-aadd-operands/`. These temporary directories are
not a durable artifact archive.

## What to do next

Do not treat the 99.85% hit rate as justification for broad replacement.
A generic wrapper would impose checks at the position and velocity sites
that often need the full adder.
The standard library already has zero, equal-magnitude, and large-gap paths.

The [zero-integration implementation](root-zero-integration.md) skips products
and divisions with zero acceleration or jerk coefficients before evaluating
them. It preserves signed zeros and keeps all six additions and their original
grouping. That removes more work than re-detecting cancellation after the
products have already been computed.

The operand data does not by itself justify a fused low-precision sum; that
would still need both an error budget and a measured cost advantage.
