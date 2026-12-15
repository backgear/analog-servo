# Trace the shared planner workload

Run all 19 planner cases through ittybench, keeping each case's trace and
flamegraph separate. By default, each file measures only the optimized
candidate planner, with all 256 samples. `--compare-baseline` also measures
the frozen original solver, adding a baseline group to each file. These are
simulated CPU measurements, not bench-validated motion or real-time guarantees.

```sh
# Uses ~/ittybench unless ITTYBENCH_ROOT or --ittybench selects another checkout.
python3 tools/motion_bench/run.py
python3 tools/motion_bench/run.py /tmp/motion.md --build /tmp/my-motion-run --jobs 4
# Start a focused experiment without overwriting the published full-workload report:
python3 tools/motion_bench/run.py --case random-moving --build /tmp/moving-probe
python3 tools/motion_bench/run.py --case random-moving --build /tmp/moving-c-ordering \
  --define MOTION_BIT_COMPARE=0
# Explicit comparison, including both solver digests for the hardware report:
python3 tools/motion_bench/run.py /tmp/comparison.md --compare-baseline
```

`--case NAME` selects a shared workload case; repeat it to select several.
Selected cases retain workload order and their original indices. The manifest
records their names and marks whether the full workload ran. A subset's digest
covers only the selected cases, not the full hardware workload. Unknown names
are errors (`inside-stop-distance` is the stop/reversal case).
`--define NAME=INTEGER` adds an experimental compiler definition and records it
in the manifest. It does not select the frozen original solver.

With `--case` and no output argument, the report goes to `<build>/report.md`.
Otherwise the default report is `benchmarks/motion-qemu.md`; the default build root is
`/tmp/servo-motion-qemu`. Each invocation creates a fresh `run-*` directory:

- `<case>.pcs`: ittybench's binary PC trace.
- `<case>.html`: self-contained interactive instruction-level flamegraph.
- `<case>.elf`, `.out`, `.regions`, `.json`: executable, semihost output,
  plugin counters, and per-sample counts.
- `<case>.replayed.json`: counts replayed from the trace. They must match
  the plugin JSON byte for byte before the run can succeed.
- `source/`: firmware, workload, and ittybench harness snapshots used by this run.
- `motion.json`, `manifest.json`: combined counts and completion manifest.

The build root also receives `motion.json` and `manifest.json` after the
whole workload and report succeed. An HTML file appears only after its replay
matches the plugin counts. The manifest records the run directory,
source hashes, harness hashes, per-case artifact hashes, and final solver
digests and measured solver names. Each case starts with the preceding
case's digests. The default manifest contains only the candidate digest;
`--compare-baseline` preserves both full-workload hashes required by
`tools/l152_benchmark_report.py`. There is no single full-workload ELF;
each case has its own ELF and hash.

Collection remains sequential to pass those digests between cases. Replay
and artifact hashing run in parallel with collection and other replays.
`--jobs` bounds the number of cases being collected or awaiting verification
(default **4**). When that limit is reached, collection waits for a replay to
finish rather than accumulating an unbounded trace backlog. `--jobs 1` runs
serially. The bound is by case count, not bytes: four large cases can still
need several gigabytes. Completed traces are retained, so total disk use grows
throughout the run even when the backlog is bounded.

Each run snapshots the external harness before starting workers, including
`rust/count_rust` sources when present. The snapshot preserves the upstream
layout and hashes the Rust sources alongside the harness; Cargo builds a
private helper rather than copying upstream build output. Upstream ittybench
edits take effect on the next run without mixing model versions in an active run. A replay failure prevents publication of the completion
manifest; already-running replays finish before the runner exits.

Only `MotionPrepare` is timed. Setup and finite/continuity/jerk audits remain
outside the marked regions. QEMU runs each solver's samples contiguously;
hardware alternates solver order to reduce order bias. The raw PC trace also
records setup and audits, which may call libm `sqrt`; those calls are outside
the measured flamegraph. In comparison mode the baseline's measured regions
also use libm roots; the optimized planner uses `MotionSqrt`.

The runner requires GCC Arm **7.2.1**, `-Os`, no LTO, matching the L152 hardware
comparison. It finds the PlatformIO compiler automatically; `--toolchain`
selects its `bin` directory explicitly. The target is Cortex-M3 at nominal
**32 MHz**, with **one modeled flash wait state** by default. `--ws 0..7`
changes the model, not the hardware. `--qemu` selects QEMU; `--timeout` sets
its timeout per case (900 seconds by default).

ittybench supplies startup, linking, collection, cycle modeling, reports,
and flamegraphs. See its README and `harness/TIMING.md` for dependencies and
model limitations. Cycle estimates are not calibrated guarantees or WCET
bounds. Trace replay runs the model again and can take much longer than
collection. PC traces can consume gigabytes; remove old `run-*` directories
when they are no longer needed.

## Inspect Append operands

Capture all six main state-integration addition sites on the host, with case,
sample, site, raw binary64 operand/result bits, and readable decimal operands:

```sh
perl tools/motion_bench/capture_append_operands.pl /tmp/append-operands
perl tools/motion_bench/append_operand_paths.pl \
  --case long-cruise --json /tmp/append-operands/long-cruise.json \
  /tmp/append-operands/operands.tsv
perl tools/test_append_operand_paths.pl
```

Omit `--case` to analyze all 19 cases. The Perl analyzer streams the trace and
classifies exact zero, cancellation, doubling, integer, and Q-format paths;
it does not infer representability from rounded decimal output. Tracing is
host-only and cannot be enabled accidentally in a timed QEMU build.

The capture also writes `audit.tsv` and fails if a plan or its existing audit
fails. Repeat `--define NAME=INTEGER` to capture an A/B variant, just as with the
timed runner. The planner retains ordinary binary64 addition; its zero-term
optimization skips only products/divisions with zero coefficients. Check the
actual private integrator against the original equations with:

```sh
perl tools/motion_bench/check_zero_integration.pl
```

See [`benchmarks/append-operand-paths.md`](../../benchmarks/append-operand-paths.md)
for distributions, and
[`benchmarks/root-zero-integration.md`](../../benchmarks/root-zero-integration.md)
for the root/integration changes. Shared limit-derived values and their costs
are documented in [`benchmarks/plan-constants.md`](../../benchmarks/plan-constants.md).
No `x/a` to `x*(1/a)` substitution is enabled by that optimization.

## Compare complete runs

The planner defaults to bit-based classification, weak-sign predicates, root
zero testing, ordered comparisons, fused next-step checks, zero-coefficient
integration, and shared per-plan constants. To isolate the older predicate
comparison, disable `MOTION_FUSED_NEXT_STEP`, `MOTION_ZERO_INTEGRATE`, and
`MOTION_PLAN_CONSTANTS` in both builds. For its
conventional-predicate side, also set `MOTION_BIT_CLASSIFY`,
`MOTION_BIT_WEAK_SIGN`, `MOTION_BIT_ROOT_ZERO`, and `MOTION_BIT_COMPARE` to `0`
using `--define` arguments. Keep the workload, compiler, and harness snapshot
fixed. The ordering helpers preserve unordered
NaN results, infinity ordering, and signed-zero equality; they do not reproduce
signaling-NaN exception flags. They are not bench-validated.

Sum measured cycles across complete runs with the readable Perl tool:

```sh
perl tools/motion_bench/compare_runs.pl --record /tmp/comparison.json \
  /tmp/before-build /tmp/after-build
```

By default it requires complete optimized-only workloads. `--allow-subset`
permits matching selected-case runs and labels their totals as partial. Both
modes require matching case order, sample counts, output digests, harness
sources, and workload-driver hash.
Per-case flash wait states must also match. It reports both cycle reduction
and speedup (`before / after`), rather than adding percentages from individual
helpers. The optional JSON record retains manifests and result summaries;
large trace files remain in the run directories.

No local harness copy is maintained in this repository; temporary run
snapshots only record provenance. Run ittybench's own tests in its
checkout; project workload checks run with:

```sh
python3 -m unittest discover -s tools -p test_motion_bench.py -v
perl tools/test_compare_motion_runs.pl
```
