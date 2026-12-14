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
# Explicit comparison, including both solver digests for the hardware report:
python3 tools/motion_bench/run.py /tmp/comparison.md --compare-baseline
```

The default report is `benchmarks/motion-qemu.md`; the default build root is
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

No local harness copy is maintained in this repository; temporary run
snapshots only record provenance. Run ittybench's own tests in its
checkout; project workload checks run with:

```sh
python3 -m unittest discover -s tools -p test_motion_bench.py -v
```
