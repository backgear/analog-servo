# Motion preparation: Cortex-M3 at 32 MHz

Times use **32 MHz** and modeled flash wait states **[2]**.
The default two wait states are conservative for both boards: F103 uses two;
L152 firmware uses one. This report does not change firmware settings.

**QEMU instruction trace with a Cortex-M3 cycle model, not hardware timing.**
No interrupts, peripheral contention, or foreground scheduling delays are modeled.
The upper column is the largest modeled sample, not a WCET guarantee.

| Region | Samples | Mean estimated cycles | Modeled cycle range | Largest upper estimate (ms) |
|---|---:|---:|---:|---:|
| rest-1-libm | 1 | 61,626.0 | 55,234–65,087 | 2.0340 |
| rest-1-integer-roots | 1 | 57,462.0 | 51,180–60,782 | 1.8994 |
| rest-100-libm | 1 | 62,461.0 | 55,891–66,089 | 2.0653 |
| rest-100-integer-roots | 1 | 57,556.0 | 51,276–60,863 | 1.9020 |
| rest-1000-libm | 1 | 74,135.0 | 66,124–78,549 | 2.4547 |
| rest-1000-integer-roots | 1 | 73,096.0 | 64,935–77,244 | 2.4139 |
| rest-accel-boundary-libm | 1 | 61,406.0 | 55,023–64,881 | 2.0275 |
| rest-accel-boundary-integer-roots | 1 | 57,377.0 | 51,106–60,701 | 1.8969 |
| long-cruise-libm | 1 | 54,066.0 | 47,962–57,529 | 1.7978 |
| long-cruise-integer-roots | 1 | 53,769.0 | 47,531–57,162 | 1.7863 |
| moving-500-libm | 1 | 150,694.0 | 133,919–159,422 | 4.9819 |
| moving-500-integer-roots | 1 | 150,127.0 | 132,935–158,648 | 4.9577 |
| moving-1000-libm | 1 | 137,785.0 | 122,345–145,929 | 4.5603 |
| moving-1000-integer-roots | 1 | 136,861.0 | 121,096–144,760 | 4.5237 |
| moving-near-stop-libm | 1 | 125,387.0 | 112,297–132,337 | 4.1355 |
| moving-near-stop-integer-roots | 1 | 127,329.0 | 113,244–134,120 | 4.1913 |
| inherited-acceleration-libm | 1 | 148,513.0 | 131,853–157,172 | 4.9116 |
| inherited-acceleration-integer-roots | 1 | 150,862.0 | 133,471–159,507 | 4.9846 |
| inherited-deceleration-libm | 1 | 99,551.0 | 88,782–105,289 | 3.2903 |
| inherited-deceleration-integer-roots | 1 | 98,169.0 | 87,189–103,615 | 3.2380 |
| reverse-libm | 1 | 89,495.0 | 79,953–94,430 | 2.9509 |
| reverse-integer-roots | 1 | 96,368.0 | 85,437–101,729 | 3.1790 |
| inside-stop-distance-libm | 1 | 92,574.0 | 82,492–97,812 | 3.0566 |
| inside-stop-distance-integer-roots | 1 | 89,026.0 | 79,122–93,909 | 2.9347 |
| lowered-limits-libm | 1 | 90,888.0 | 80,241–96,659 | 3.0206 |
| lowered-limits-integer-roots | 1 | 89,444.0 | 78,729–94,975 | 2.9680 |
| large-offset-libm | 1 | 61,782.0 | 55,366–65,255 | 2.0392 |
| large-offset-integer-roots | 1 | 57,618.0 | 51,312–60,950 | 1.9047 |
| jerk-disabled-libm | 1 | 24,074.0 | 21,385–25,944 | 0.8107 |
| jerk-disabled-integer-roots | 1 | 27,748.0 | 24,555–29,790 | 0.9309 |
| velocity-transition-libm | 1 | 30,228.0 | 26,708–32,479 | 1.0150 |
| velocity-transition-integer-roots | 1 | 29,940.0 | 26,413–32,146 | 1.0046 |
| pause-libm | 1 | 30,995.0 | 27,559–33,217 | 1.0380 |
| pause-integer-roots | 1 | 30,880.0 | 27,378–33,054 | 1.0329 |
| random-moving-libm | 8 | 66,242.1 | 27,072–100,629 | 3.1447 |
| random-moving-integer-roots | 8 | 64,261.5 | 26,951–89,773 | 2.8054 |
| random-short-retarget-libm | 8 | 139,916.8 | 93,467–191,854 | 5.9954 |
| random-short-retarget-integer-roots | 8 | 138,413.6 | 91,295–188,235 | 5.8823 |
| filter-average-before | 25 | 201.0 | 149–294 | 0.0092 |
| filter-average-after | 25 | 73.0 | 69–76 | 0.0024 |

Budget comparison: regions containing `-integer-roots`.
Largest upper estimate across these cases: **5.8823 ms**.
Compared with the **10 ms** handoff: **fits these modeled cases**.
Calibrate with DWT and monitor late-plan diagnostics under real USB/control load.

Compiler: `arm-none-eabi-gcc (GNU Tools for Arm Embedded Processors 7-2017-q4-major) 7.2.1 20170904 (release) [ARM/embedded-7-branch revision 255204] -Os`. No LTO.

Source revision: `0c752edeb103cb96d8d4985d8b15faa9579840de`.

Input JSON SHA-256: `651a05851886a9afda33d1cc9a0e4399fd6f2b47479a55b7d7b19e38bc7c18dc`.

ELF SHA-256: `9681493b047f32615dc6af8ecd31e515bdc0283d894a9289e20b59241071e46e`.
