# Measure the planner at 32 MHz without running the servo

The disposable benchmark compares the current Newton planner with a frozen
bisection oracle, then checks finite values, phase continuity, jerk limits,
and output digests. Hardware and QEMU use one workload definition in
`firmware/test/support/MotionBenchCases.h`: every case, all 256 sample indices,
both solvers, and the same untimed audits. There is no reduced QEMU subset.

**Physically inhibit the amplifier before flashing.** Reset leaves output
pins floating; the absence of output initialization is not a drive inhibit.
The image replaces installed firmware. It initializes no GPIO, DAC, PWM, USB,
ADC, or control ISR. Back up flash first. Do not restore servo firmware to an
enabled drive as part of an unattended benchmark script.

## Run the shared bench

Run from the repository root, with only the intended L152 connected to ST-LINK.
The hardware runner uses OpenOCD's local Tcl port 6666; do not run another
OpenOCD server. The tested board has no HSE/MCO signal, so the image uses
nominal 16 MHz HSI ×6 /3 = 32 MHz, Range 1, one flash wait state, prefetch,
and 64-bit flash access. This does not establish HSI USB accuracy.

```sh
mkdir -p .cache/l152-bench
openocd -f interface/stlink.cfg -f target/stm32l1.cfg \
  -c 'reset_config none; init; halt; dump_image .cache/l152-bench/original-flash.bin 0x08000000 0x80000; shutdown'
pio run -d firmware -e motion_bench_l152
python tools/run_l152_benchmark.py \
  --elf firmware/.pio/build/motion_bench_l152/firmware.elf \
  --env motion_bench_l152 --out .cache/l152-bench/hardware \
  --runs 3 --amplifier-disabled

python3 tools/motion_bench/run.py .cache/l152-bench/qemu.md \
  --build .cache/l152-bench/qemu --compare-baseline
python tools/l152_benchmark_report.py \
  --baseline .cache/l152-bench/hardware \
  --qemu .cache/l152-bench/qemu/motion.json \
  --qemu-manifest .cache/l152-bench/qemu/manifest.json \
  --output benchmarks/l152-hardware.md
```

Use fresh output directories: the runners overwrite files with the same names.
Archive the hardware ELF before another PlatformIO build removes its environment
directory. The runner archives it automatically in its output directory.

QEMU defaults to one modeled flash wait state for this bench. It snapshots the
sources and runs every execution through an in-process counter, avoiding huge
text traces without sampling or memoizing repeated inputs. See
`motion_bench/README.md` for dependencies and model limits. The comparison
report rejects mismatched cases/sample counts or either output digest.

## Interpret the hardware diagnostics

Each hardware pass records DWT min/max/total timings and the worst sample index
for both solvers. A separate diagnostic planner copy replays new candidate
maxima **outside the timed region**. It records Newton iterations, midpoint
fallbacks, triangular/capped branches, and inclusive per-stage DWT times. Its
output must match the timed planner bit-for-bit. Diagnostic timings include
instrumentation and are not the measured call time; nested stages must not be
summed as independent costs.

Every run starts with one software system reset. `reset_config none` is
deliberate: this board's NRST wire is absent. The runner clears the completion
marker before resuming so retained SRAM cannot pass an unfinished run. It
rejects setup errors, timeouts, incomplete runs, wrong clock/flash/voltage
settings, workload mismatches, rejected plans, audit/replay failures, and
changing planner digests. It retains raw result/audit/detail/register dumps,
the ELF, JSON, and the OpenOCD log.

The clock check compares DWT progression with host elapsed time over one second.
It detects a gross divider mistake but is not a calibrated scope measurement.
Reported times use the nominal clock. Compute measurements disable interrupts
and SysTick; they do not include USB or servo scheduling contention.

## Recovery and scope

The runner leaves the board in the CPU-only completion loop. To restore saved
main flash later, with the amplifier still physically inhibited:

```sh
openocd -f interface/stlink.cfg -f target/stm32l1.cfg \
  -c 'reset_config none; program .cache/l152-bench/original-flash.bin 0x08000000 verify reset exit'
```

A full main-flash backup includes saved configuration on this board. It does not
include L1 data EEPROM or option bytes; this experiment changes neither.

A pass establishes repeatable CPU computation on one board at the tested supply
and ambient conditions. It is not motion validation, a WCET bound, or proof of
control deadlines under ISR/USB load. Before relying on a scheduling margin,
measure the complete control/USB workload and its jitter.

The harness supports only the L152 at its rated 32 MHz. It does not configure
an overclock. Any `MOTION_SOLVER` selection flag fails compilation; the frozen
oracle stays separately named and explicitly labelled as the baseline.
