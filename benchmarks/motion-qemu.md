# Shared planner bench: Cortex-M3 at 32 MHz

Times use **32 MHz** and modeled flash wait states **[1]**.
Wait states are a model parameter, not a change to hardware registers.

**QEMU instruction trace with model(s) cortex-m3, not hardware timing.**
No interrupts, peripheral contention, or foreground scheduling delays are modeled.
The upper column is the largest modeled sample, not a WCET guarantee.

| Region | Samples | Mean estimated cycles | Modeled cycle range | Largest upper estimate (ms) |
|---|---:|---:|---:|---:|
| rest-1-candidate | 256 | 31,153.0 | 27,468–33,288 | 1.0402 |
| rest-100-candidate | 256 | 31,212.0 | 27,532–33,334 | 1.0417 |
| rest-1000-candidate | 256 | 36,338.0 | 32,023–38,722 | 1.2101 |
| rest-accel-boundary-candidate | 256 | 31,138.0 | 27,453–33,273 | 1.0398 |
| long-cruise-candidate | 256 | 25,034.0 | 22,120–26,876 | 0.8399 |
| moving-500-candidate | 256 | 55,562.0 | 48,707–59,165 | 1.8489 |
| moving-1000-candidate | 256 | 59,726.0 | 52,245–63,662 | 1.9894 |
| moving-near-stop-candidate | 256 | 62,416.0 | 54,574–66,696 | 2.0842 |
| inherited-acceleration-candidate | 256 | 59,169.0 | 51,874–62,909 | 1.9659 |
| inherited-deceleration-candidate | 256 | 54,695.0 | 48,010–58,153 | 1.8173 |
| reverse-candidate | 256 | 48,733.0 | 42,943–51,732 | 1.6166 |
| inside-stop-distance-candidate | 256 | 46,696.0 | 41,131–49,604 | 1.5501 |
| lowered-limits-candidate | 256 | 39,445.0 | 34,825–42,140 | 1.3169 |
| large-offset-candidate | 256 | 31,285.0 | 27,576–33,432 | 1.0448 |
| jerk-disabled-candidate | 256 | 16,556.0 | 14,659–17,944 | 0.5607 |
| velocity-transition-candidate | 256 | 15,311.0 | 13,555–16,681 | 0.5213 |
| pause-candidate | 256 | 17,962.0 | 15,881–19,463 | 0.6082 |
| random-moving-candidate | 256 | 37,592.8 | 10,828–64,720 | 2.0225 |
| random-short-retarget-candidate | 256 | 63,216.5 | 45,641–78,890 | 2.4653 |

Budget comparison: regions containing `-candidate`.
Largest upper estimate across these cases: **2.4653 ms**.
Compared with the **10 ms** budget: **fits these modeled cases**.
Calibrate against DWT measurements under the intended hardware load.

Compiler: `arm-none-eabi-gcc (GNU Tools for Arm Embedded Processors 7-2017-q4-major) 7.2.1 20170904 (release) [ARM/embedded-7-branch revision 255204] -Os`. No LTO.

Source revision: `snapshot manifest SHA-256 d76b23fa982e060cc8a2eab2c74d27a095bf6ccda83fac506a1dae29510711cb`.

Input JSON SHA-256: `484c003d77477fe8797587c022252c55ad6c7eed22c3ec0196a1e115f0286283`.
