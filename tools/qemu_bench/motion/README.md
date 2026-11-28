# Run the same planner bench in QEMU and on the L152

Measure every case and sample in `firmware/test/support/MotionBenchCases.h`.
That file defines the workload for both runners: 19 cases, 256 sample indices,
the frozen bisection oracle and the current Newton planner, plus the same
untimed continuity/finite/jerk audits and per-solver output digests. Fixed
inputs intentionally repeat. There is no runner-local reduced sample count.

```sh
tools/qemu_bench/motion/run.sh
# Change the destination, not the workload:
tools/qemu_bench/motion/run.sh /tmp/motion.md
```

The default report is `benchmarks/motion-qemu.md`. The default build directory
is `/tmp/servo-motion-qemu`; set `QB_MOTION_BUILD` to preserve another run.
It contains source snapshots, the ELF, per-sample instruction/cycle-model JSON,
a completion/workload/digest manifest, semihosting output, and binary counters.
Compilation uses the snapshots so later source edits cannot change provenance.

Times use nominal **32 MHz, one modeled flash wait state**, GCC Arm 7.2.1 `-Os`,
and no LTO, matching the L152 hardware bench settings. `QB_WS` can change the
model setting without changing the workload. QEMU still supplies instruction
execution, not Cortex-M3 timing. Point and upper estimates are model outputs,
not calibrated guarantees or WCET bounds.

The runner uses `../run_fast.sh` to aggregate counts in a single-vCPU QEMU
plugin instead of writing billions of text trace lines. The instruction cost
tables come from the existing `count.py`; the flash-fetch, branch, IT-block,
and instruction rules are unchanged. Tests compare the plugin with the text
tracer at wait states 0, 1, and 2. The transport change does not skip executions
or memoize repeated inputs. The text tracer remains available in `../run.sh`.

The fast runner needs a host C compiler, pkg-config/GLib development headers,
and QEMU's `qemu-plugin.h` for the installed plugin API. Missing dependencies
or a failed/incomplete run are errors, not reasons to publish partial results.
The workload manifest rejects missing cases or samples. On the tested host a
full run takes a few minutes and writes megabytes, rather than a huge text log.

QEMU groups a solver's samples contiguously; hardware alternates solver order
to reduce order bias. Both measure only `MotionPrepare`. Setup, audits, USB,
interrupt service, and publication/scheduling work are outside those timings.
For a hardware comparison, use `tools/README-l152-benchmark.md`; the report tool
checks workload dimensions and both output digests before comparing timings.

Check the hardware control ISR and sustained USB load before claiming realtime
headroom. Neither runner validates motion or environmental operating margins.
