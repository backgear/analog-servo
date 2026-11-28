# Counting instructions in qemu

`tools/qemu_bench/` answers one question without a board on the bench:
*how many instructions does this piece of firmware code execute on a
Cortex-M3?* It runs a bare-metal image in `qemu-system-arm`, logs every
executed instruction, and counts the ones between two marker calls.

It also estimates **cycles**, as a band plus a single best guess (see
[Cycle estimates](#cycle-estimates)).

!!! warning "Cycles are a model"
    qemu doesn't model M3 timing; `count.py` adds a timing model on top
    of the exact instruction trace. Use it to compare two versions of the
    same code, then confirm on hardware with the DWT cycle counter.

## Full shared planner bench

[`motion/run.sh`](motion/README.md) runs the same cases, all 256 sample indices,
both solvers, and audits as the L152 CPU bench. It defaults to one modeled wait
state to match that board. Hardware/QEMU reports reject mismatched coverage or
output digests.

`run_fast.sh ELF PREFIX` applies the same model through a single-vCPU QEMU
plugin, without a per-instruction text log. It still executes/counts the full
workload. Its binary aggregates are decoded by `count.py`; tests compare it
against the text tracer at all three wait-state settings. See the motion
README for plugin build dependencies. The generic text runner remains below.

## Comparison settings and optional self-check

The runner defaults to **two modeled flash wait states**. The F103 firmware at
72 MHz uses two; the L152 firmware at 32 MHz uses **one**, not two. We deliberately
model two for both as a conservative comparison setting rather than add another
benchmark environment. Set `QB_WS=1` for an L152-specific study or `QB_WS=0` for RAM.
These settings do not change the firmware's clock or FLASH_ACR registers. No LTO
is used: the generated instructions should remain easy to inspect and debug.

A standalone firmware benchmark was used during the original model development
to check flash-line behavior and the divide estimate (historical bench work,
not repeated in this pass). That motivated the two-line fetch model and the
six-cycle UDIV point estimate. It does not make six cycles an operand-independent
latency or establish a worst-case bound. Original raw calibration records have
not been recovered here; do not treat this note as a fresh quantitative result.

`selfcheck.c` preserves an optional repeatable probe, separate from normal builds:

```sh
. tools/qemu_bench/env.sh
qb_link /tmp/selfcheck.elf -DQB_SELF_CHECK_QEMU tools/qemu_bench/selfcheck.c
tools/qemu_bench/run.sh /tmp/selfcheck.elf /tmp/selfcheck
```

For a hardware comparison, compile the same file without `QB_SELF_CHECK_QEMU`
into a disposable board harness, call `QbSelfCheck()`, and inspect `qbSelfCheck`.
It varies divide operands and exercises sequential lines and branch refills.
Measure/subtract the DWT-read and call overhead, record clock/prefetch settings,
and compare ranges rather than forcing every divide to the average. It is not
wired into servo builds or CI, and must not be flashed with a live motor drive.
The self-check source was compiled here; its hardware path has not been rerun.

Build and simulator failures now propagate. A timeout, fault, missing disassembly,
or incomplete region list must not produce a successful JSON result. Trace files
can be large and are removed unless `KEEP_LOG=1` is set.

## Checked-in Markdown reports

Convert successful counter JSON without rerunning QEMU:

```sh
python3 tools/qemu_bench/report.py /tmp/ex.json --mhz 32 --budget-ms 10 \
    --elf /tmp/ex.elf --compiler "arm-none-eabi-gcc 7.2.1 -Os" \
    --output /tmp/example.md
```

The report names the clock and wait-state model, keeps milliseconds explicit,
records input/ELF hashes, and compares the largest modeled sample with the budget.
Use 32 MHz and two modeled wait states for a single conservative board comparison.
A sample maximum is not a WCET guarantee; interrupts and scheduling remain outside
this model. Report generation is deterministic, with no generation timestamp.

## What you need

Nothing beyond what's already installed:

- `qemu-system-arm` with the `mps2-an385` machine (a Cortex-M3, the same
  core as the F103 and L152).
- PlatformIO's `toolchain-gccarmnoneeabi`. `env.sh` puts it on `PATH`.
- `python3` (stdlib only) for the counter.

## No special object per test

You don't write a test object or a fixture. Any code between
`mark_begin()` and `mark_end()` is a counted *region*. Before each group
of regions, the program prints one line over semihosting naming the group
and how many regions it contains. The counter pairs names with regions
in order:

```c
#include <math.h>
void semi_puts(const char *);                       /* from start.c */
__attribute__((noinline)) void mark_begin(void) { __asm__ volatile(""); }
__attribute__((noinline)) void mark_end(void)   { __asm__ volatile(""); }
volatile double sink;                               /* keeps results alive */
static const double in[4] = {2, 1e-3, 12345.678, 1e9};

int main(void) {
    semi_puts("sqrt 4\n");                          /* name, region count */
    for (int i = 0; i < 4; i++) { mark_begin(); sink = sqrt(in[i]); mark_end(); }
    return 0;                                       /* start.c exits qemu */
}
```

That's `tools/qemu_bench/example.c`. To build, run, and count it:

```sh
. tools/qemu_bench/env.sh
qb_link /tmp/ex.elf tools/qemu_bench/example.c
QB_WS=2 tools/qemu_bench/run.sh /tmp/ex.elf /tmp/ex   # 2 flash wait states
cat /tmp/ex.json
```

```json
{"sqrt": {"min": 972, "max": 1096, "mean": 1052.0, "n": 4,
          "cycles": {"ws": 2, "min_lo": 1520, "max_hi": 2186,
                     "mean_lo": 1686.2, "mean_est": 1860.0, "mean_hi": 1983.0,
                     "mean_flash_stall": 475.0},
          "series": [[1096, 1845, 2042, 2186], ...],
          "profile": {"__ieee754_sqrt": 3516, "__nedf2": 248, ...}}}
```

`min`/`max`/`mean` are instructions. `series` has one
`[instructions, cycles_lo, cycles_est, cycles_hi]` row per region in
execution order: that's the data to plot over time.

`profile` gives the total instructions per symbol, summed over the
group's regions. Divide by `n` for per-call numbers. This is usually the
most useful part, because it shows *which* library routine is eating the
time.

Firmware sources can be linked in directly, as long as they don't touch
the HAL. Compile them with `$QB_CFLAGS` and pass the `.o` files to
`qb_link`. To compare variants without changing the production source,
compile another object with different feature definitions and renamed
public entry points.

## The pieces

| File | Job |
|---|---|
| `start.c` | The preamble: vector table, `.data`/`.bss` setup, `semi_puts()`, exit through semihosting so qemu stops when `main` returns, a fault handler that prints `FAULT` and exits 99, `_sbrk` for newlib |
| `link.ld` | Flash at 0x0, RAM at 0x20000000 (mps2-an385's layout, 4 MB each) |
| `env.sh` | `PATH`, `QB_CFLAGS` (`-mcpu=cortex-m3 -mthumb -Os`, same as the firmware), `qb_link` |
| `run.sh ELF BASE` | Runs qemu and writes `BASE.out` (semihost text), `BASE.json` (counts). `QB_WS=N` sets flash wait states. Deletes the trace unless `KEEP_LOG=1` |
| `count.py` | Walks the trace and counts each region, minus the marker calls themselves, and runs the cycle model |
| `report.py` | Renders counter JSON as a reproducible Markdown table with explicit time units |

## How the counting works

`run.sh` starts qemu with:

```sh
qemu-system-arm -M mps2-an385 ... \
  -accel tcg,one-insn-per-tb=on -d exec,nochain -D trace.log
```

`one-insn-per-tb` makes every translation block exactly one instruction,
and `-d exec,nochain` logs every block executed. Together they give one
log line per executed instruction, carrying its PC. `count.py` maps PCs
to symbols with `arm-none-eabi-nm`. A region starts at the first PC
after `mark_begin` returns and ends at the entry to `mark_end`.

Costs and limits:

- **Traces are big.** About 70 bytes per instruction; a planner run
  logs over 1 GB, which is why `run.sh` deletes them. Keep regions small,
  or count fewer repetitions.
- **Speed.** About 1–2 M instructions per second with tracing on. The
  run time grows with the number of samples and code executed outside regions.
- **Call overhead is in the count.** It includes loading arguments and
  storing the result. Measure a `noinline` identity function the same
  way and subtract it if kernel-only cost matters.
- **Inputs matter.** Soft-float and `__udivmoddi4` take data-dependent
  paths. Use realistic inputs, and look at min/max, not only the mean.
  (One input generator bug here silently tested only the short path of
  `isqrt64` until min = max gave it away.)
- **No peripherals.** HAL code, DWT, and interrupts don't exist here.
  Benchmark pure functions.

## Cycle estimates

The trace gives the exact instruction sequence, so `count.py` disassembles
the ELF once and gives every executed instruction a cost from the
Cortex-M3 timing table (ARM DDI 0337, "Cortex-M3 instruction set
summary"). The trace also supplies two things a static count can't: whether
each branch was taken (the next PC isn't the next instruction), and which
instructions run inside an `IT` block.

Some costs depend on data the trace doesn't record, so each instruction
gets three numbers: lo, est, hi.

| Instruction | lo | est | hi | Why it varies |
|---|---:|---:|---:|---|
| `UDIV`/`SDIV` | 2 | 6 | 12 | early exit depends on operand values |
| `UMULL`/`SMULL` | 3 | 4 | 5 | likewise |
| `UMLAL`/`SMLAL` | 4 | 5 | 7 | likewise |
| taken branch, PC write | 1+1 | 1+2 | 1+3 | pipeline refill depends on target alignment and width |
| `LDR`/`STR` single | 1–2 | 1–2 | 2 | 1 when pipelined behind another load/store (known from the trace) |
| `IT` | 0 | 1 | 1 | can fold into the previous instruction |
| failed condition in an `IT` block | 1 | full | full | the trace doesn't say which condition failed |
| everything else | table | table | table | fixed: `PUSH`/`POP`/`LDM`/`STM` 1+N, `LDRD` 3, `MLA` 2, … |

The **est** column is one fixed pick inside each range, so a chart can
show a single cycle-shaped line. Before and after use the same rules, so
comparisons use the same assumptions even if the absolute level is off.
The **band** (lo–hi) covers the modeled instruction costs, not all silicon
or scheduling effects; it is not a hardware execution-time bound.

**Flash wait states** (`QB_WS`; F103 at 72 MHz: 2, L152 at 32 MHz: 1,
0 to model running from RAM) are simulated rather than banded. Flash is
read in 64-bit lines into a two-line prefetch buffer (F103 RM0008,
"Prefetch buffer"; the L1 behaves the same with `ACC64` and `PRFTEN`
set). The prefetch works per line, not per page; pages are only the erase
unit. The model:

- An instruction in a line already in the buffer costs nothing extra.
- Using a line starts the background fetch of the next line, which takes
  ws+1 cycles. A sequential instruction waits only for whatever is left
  of that time.
- A jump to a line that isn't buffered stalls ws cycles.
- Literal-pool loads (`ldr rX, [pc, #n]`) are data reads from flash and
  pay the wait states in est and hi.

The model clock advances by the lo cost, so its stalls are an upper
estimate, and the same stall goes into lo, est, and hi.
`mean_flash_stall` reports it separately. For branchy soft-float code at
2 WS it is about 0.45 cycles per instruction, almost all from taken
branches.

**What it doesn't model:** bus contention with DMA, interrupts, the
D-code/I-code split for literal loads beyond a flat wait-state charge,
and anything about real silicon that the timing table rounds off.
Calibrate on a board: wrap a kernel in DWT `CYCCNT` reads, compare
against `mean_est`, and if the gap is a consistent ratio, apply it to
everything.

## Accuracy runs go on the host

Instruction counts come from qemu, but error measurements are much
faster on the host. The same C compiled with `gcc -ffp-contract=off`
rounds like libgcc's soft-float: both are correctly rounded IEEE double,
and `-ffp-contract=off` stops the compiler from fusing multiply-adds.
Run accuracy sweeps separately from the trace harness. Do not infer
numerical correctness from lower instruction counts.
