# Shared planner bench: Cortex-M3 at 32 MHz

Times use **32 MHz** and modeled flash wait states **[1]**.
The default two wait states are conservative for both boards: F103 uses two;
L152 firmware uses one. This report does not change firmware settings.

**QEMU instruction trace with a Cortex-M3 cycle model, not hardware timing.**
No interrupts, peripheral contention, or foreground scheduling delays are modeled.
The upper column is the largest modeled sample, not a WCET guarantee.

| Region | Samples | Mean estimated cycles | Modeled cycle range | Largest upper estimate (ms) |
|---|---:|---:|---:|---:|
| rest-1-baseline | 256 | 460,681.0 | 406,779–487,962 | 15.2488 |
| rest-1-candidate | 256 | 39,141.0 | 33,845–42,140 | 1.3169 |
| rest-100-baseline | 256 | 458,950.0 | 403,724–487,984 | 15.2495 |
| rest-100-candidate | 256 | 39,202.0 | 33,908–42,188 | 1.3184 |
| rest-1000-baseline | 256 | 467,444.0 | 411,261–497,157 | 15.5362 |
| rest-1000-candidate | 256 | 47,624.0 | 41,027–51,217 | 1.6005 |
| rest-accel-boundary-baseline | 256 | 456,351.0 | 402,450–484,128 | 15.1290 |
| rest-accel-boundary-candidate | 256 | 39,065.0 | 33,784–42,064 | 1.3145 |
| long-cruise-baseline | 256 | 70,564.0 | 60,773–78,095 | 2.4405 |
| long-cruise-candidate | 256 | 36,091.0 | 30,943–39,115 | 1.2223 |
| moving-500-baseline | 256 | 465,878.0 | 411,128–493,774 | 15.4304 |
| moving-500-candidate | 256 | 67,838.0 | 58,377–72,881 | 2.2775 |
| moving-1000-baseline | 256 | 472,396.0 | 416,447–501,359 | 15.6675 |
| moving-1000-candidate | 256 | 73,375.0 | 62,968–78,931 | 2.4666 |
| moving-near-stop-baseline | 256 | 473,358.0 | 417,261–502,190 | 15.6934 |
| moving-near-stop-candidate | 256 | 73,827.0 | 63,538–79,475 | 2.4836 |
| inherited-acceleration-baseline | 256 | 479,125.0 | 422,522–508,202 | 15.8813 |
| inherited-acceleration-candidate | 256 | 72,932.0 | 62,746–78,260 | 2.4456 |
| inherited-deceleration-baseline | 256 | 474,727.0 | 418,206–503,956 | 15.7486 |
| inherited-deceleration-candidate | 256 | 68,190.0 | 58,698–73,173 | 2.2867 |
| reverse-baseline | 256 | 486,993.0 | 429,310–516,324 | 16.1351 |
| reverse-candidate | 256 | 63,967.0 | 55,153–68,549 | 2.1422 |
| inside-stop-distance-baseline | 256 | 497,426.0 | 437,453–528,547 | 16.5171 |
| inside-stop-distance-candidate | 256 | 60,510.0 | 52,175–64,877 | 2.0274 |
| lowered-limits-baseline | 256 | 117,726.0 | 101,736–128,480 | 4.0150 |
| lowered-limits-candidate | 256 | 61,431.0 | 52,402–66,420 | 2.0756 |
| large-offset-baseline | 256 | 460,817.0 | 406,892–488,108 | 15.2534 |
| large-offset-candidate | 256 | 39,268.0 | 33,948–42,279 | 1.3212 |
| jerk-disabled-baseline | 256 | 148,134.0 | 128,340–159,182 | 4.9744 |
| jerk-disabled-candidate | 256 | 22,566.0 | 19,454–24,611 | 0.7691 |
| velocity-transition-baseline | 256 | 51,633.0 | 44,416–57,955 | 1.8111 |
| velocity-transition-candidate | 256 | 22,477.0 | 19,280–24,591 | 0.7685 |
| pause-baseline | 256 | 49,018.0 | 42,208–55,153 | 1.7235 |
| pause-candidate | 256 | 23,962.0 | 20,676–26,089 | 0.8153 |
| random-moving-baseline | 256 | 108,819.4 | 28,123–559,126 | 17.4727 |
| random-moving-candidate | 256 | 52,905.6 | 15,268–89,756 | 2.8049 |
| random-short-retarget-baseline | 256 | 484,705.9 | 415,561–528,840 | 16.5263 |
| random-short-retarget-candidate | 256 | 76,930.3 | 55,874–94,114 | 2.9411 |

Budget comparison: regions containing `-candidate`.
Largest upper estimate across these cases: **2.9411 ms**.
Compared with the **10 ms** handoff: **fits these modeled cases**.
Calibrate with DWT and monitor late-plan diagnostics under real USB/control load.

Compiler: `arm-none-eabi-gcc (GNU Tools for Arm Embedded Processors 7-2017-q4-major) 7.2.1 20170904 (release) [ARM/embedded-7-branch revision 255204] -Os`. No LTO.

Source revision: `snapshot manifest SHA-256 7b6aedca06e35f83ab5619760364274b1c3940484befc3894fe0c0ed5ec8ac8f`.

Input JSON SHA-256: `880252489e3f024b01bc99c5cffbfa43b5379bffb01647815ddc41875064ee7a`.

ELF SHA-256: `ba6239690e1c5f0bd2aa36989899cfb2ffc24094af021c9855eaf90dcd6950cb`.
