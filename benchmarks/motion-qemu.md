# Shared planner bench: Cortex-M3 at 32 MHz

Times use **32 MHz** and modeled flash wait states **[1]**.
Wait states are a model parameter, not a change to hardware registers.

**QEMU instruction trace with model(s) cortex-m3, not hardware timing.**
No interrupts, peripheral contention, or foreground scheduling delays are modeled.
The upper column is the largest modeled sample, not a WCET guarantee.

| Region | Samples | Mean estimated cycles | Modeled cycle range | Largest upper estimate (ms) |
|---|---:|---:|---:|---:|
| rest-1-candidate | 256 | 34,876.0 | 30,382–37,459 | 1.1706 |
| rest-100-candidate | 256 | 34,946.0 | 30,454–37,516 | 1.1724 |
| rest-1000-candidate | 256 | 41,097.0 | 35,747–44,044 | 1.3764 |
| rest-accel-boundary-candidate | 256 | 34,806.0 | 30,327–37,389 | 1.1684 |
| long-cruise-candidate | 256 | 29,188.0 | 25,376–31,520 | 0.9850 |
| moving-500-candidate | 256 | 61,723.0 | 53,420–66,166 | 2.0677 |
| moving-1000-candidate | 256 | 66,407.0 | 57,336–71,271 | 2.2272 |
| moving-near-stop-candidate | 256 | 68,602.0 | 59,293–73,742 | 2.3044 |
| inherited-acceleration-candidate | 256 | 65,894.0 | 57,044–70,530 | 2.2041 |
| inherited-deceleration-candidate | 256 | 61,147.0 | 52,991–65,438 | 2.0449 |
| reverse-candidate | 256 | 55,539.0 | 48,319–59,297 | 1.8530 |
| inside-stop-distance-candidate | 256 | 53,014.0 | 46,104–56,643 | 1.7701 |
| lowered-limits-candidate | 256 | 48,230.0 | 41,783–51,883 | 1.6213 |
| large-offset-candidate | 256 | 35,008.0 | 30,490–37,603 | 1.1751 |
| jerk-disabled-candidate | 256 | 19,324.0 | 16,836–21,045 | 0.6577 |
| velocity-transition-candidate | 256 | 17,877.0 | 15,568–19,531 | 0.6103 |
| pause-candidate | 256 | 20,236.0 | 17,663–21,993 | 0.6873 |
| random-moving-candidate | 256 | 43,836.8 | 12,689–75,013 | 2.3442 |
| random-short-retarget-candidate | 256 | 70,013.8 | 50,319–86,988 | 2.7184 |

Budget comparison: regions containing `-candidate`.
Largest upper estimate across these cases: **2.7184 ms**.
Compared with the **10 ms** budget: **fits these modeled cases**.
Calibrate against DWT measurements under the intended hardware load.

Compiler: `arm-none-eabi-gcc (GNU Tools for Arm Embedded Processors 7-2017-q4-major) 7.2.1 20170904 (release) [ARM/embedded-7-branch revision 255204] -Os`. No LTO.

Source revision: `snapshot manifest SHA-256 1dddfc34600d6f27b303ad3c2266cdb06593145e697e41ba3f1b71de19584940`.

Input JSON SHA-256: `cfc87d34ced326c772d17eb1e57a6e72b39604c326fea1fc6f9483751614f080`.
