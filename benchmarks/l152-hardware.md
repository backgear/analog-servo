# L152 planner compute time on hardware

**CPU-only measurements, not motion/USB validation or WCET bounds.**

Clock: nominal **32 MHz**, HSI ×6 /3, Range 1, one flash wait state.
Completed **2** software reset/run passes; each ran both planners
on **19 cases × 256 repetitions**.
No rejected plans or finite/continuity/jerk audit failures. Planner digests
match across resets: `0x103bff25`, `0x49e03fa1`.

The table shows the current Newton planner, not the frozen bisection oracle.
Interrupts and SysTick were disabled; no motor IO or USB was initialized.

| Case | Worst input | Iterations / fallbacks | Observed max (ms) | QEMU point max (ms) | QEMU upper max (ms) |
|---|---:|---:|---:|---:|---:|
| rest-1 | 0 | 0 / 0 | 1.2133 | 1.2232 | 1.3169 |
| rest-100 | 0 | 0 / 0 | 1.2180 | 1.2251 | 1.3184 |
| rest-1000 | 0 | 0 / 0 | 1.4661 | 1.4883 | 1.6005 |
| rest-accel-boundary | 0 | 0 / 0 | 1.2084 | 1.2208 | 1.3145 |
| long-cruise | 0 | 0 / 0 | 1.0981 | 1.1278 | 1.2223 |
| moving-500 | 0 | 5 / 0 | 2.1075 | 2.1199 | 2.2775 |
| moving-1000 | 0 | 6 / 1 | 2.2701 | 2.2930 | 2.4666 |
| moving-near-stop | 0 | 6 / 0 | 2.3018 | 2.3071 | 2.4836 |
| inherited-acceleration | 0 | 5 / 0 | 2.2618 | 2.2791 | 2.4456 |
| inherited-deceleration | 0 | 4 / 0 | 2.1134 | 2.1309 | 2.2867 |
| reverse | 0 | 0 / 0 | 1.9761 | 1.9990 | 2.1422 |
| inside-stop-distance | 0 | 0 / 0 | 1.8693 | 1.8909 | 2.0274 |
| lowered-limits | 56 | 0 / 0 | 1.8576 | 1.9197 | 2.0756 |
| large-offset | 0 | 0 / 0 | 1.2167 | 1.2271 | 1.3212 |
| jerk-disabled | 0 | 0 / 0 | 0.6936 | 0.7052 | 0.7691 |
| velocity-transition | 0 | 0 / 0 | 0.6838 | 0.7024 | 0.7685 |
| pause | 0 | 0 / 0 | 0.7394 | 0.7488 | 0.8153 |
| random-moving | 212 | 0 / 0 | 2.5742 | 2.6174 | 2.8049 |
| random-short-retarget | 48 | 6 / 2 | 2.7371 | 2.7378 | 2.9411 |

Worst observed: **2.7371 ms**.

Coarse host/DWT clock check: 31.973–31.978 MHz.
Host/SWD latency limits accuracy; this is not a scope measurement.

Raw results: `.cache/l152-arithmetic/final`.
ELF SHA-256: `b5a66c52f0497736f610d188132bd827d1eb2dde85ca8994742ce0eab820aa4a`.

Compiler: GCC Arm 7.2.1, release `-Os`, no LTO. Integer-seeded roots
and centered Newton tolerance are enabled. Software resets are not
power cycles; supply and temperature were not swept.

QEMU modeled flash wait states: **[1]**; hardware uses one.
Both runners execute the same workload: cases, sample indices, solvers,
and audits. Workload dimensions and both output digests are checked
before comparison. Model point/upper columns take their maxima over
the full bench; their worst input need not be the hardware worst input.

QEMU JSON SHA-256: `880252489e3f024b01bc99c5cffbfa43b5379bffb01647815ddc41875064ee7a`.
QEMU manifest: `.cache/l152-arithmetic/qemu-final/manifest.json`.

## Changes at 32 MHz

| Build | Worst observed (ms) | 10 ms / observed maximum |
|---|---:|---:|
| Before | 6.0372 | 1.656× |
| Transition splitting | 5.5706 | 1.795× |
| Reciprocal root | 4.9529 | 2.019× |
| Progress safeguard | 2.7720 | 3.607× |
| Weighted direct root | 2.7645 | 3.617× |
| Current | 2.7371 | 3.654× |

This ratio describes isolated measured compute headroom, not a safety
factor or a scheduling guarantee with ISR/USB contention.
