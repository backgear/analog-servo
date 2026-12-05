# Recover from a stalled control loop

The F103 independent watchdog resets the MCU if the 1 kHz control loop
stops completing. Startup then holds torque at zero, latches
`watchdog_reset`, and brings communications back. It does not automatically
resume motion.

**Not yet bench-validated.** Register tests and firmware builds do not
establish the timeout, reset-time output behavior, or SWD halt behavior on
real hardware. This feature is F103-only; the L152 build is unchanged apart
from recognizing the additional fault reason.

## Operation

`watchdog_f1.c` refreshes the IWDG only at the end of a completed control
tick, including disabled and faulted ticks. USB and the superloop do not
refresh it. This catches a stuck control ISR or masked interrupts; it does
not catch a stuck superloop while control interrupts continue to run, nor
incorrect control calculations that still complete.

The running timeout is nominally **20 ms**: LSI / 4, reload 199. With an
LSI frequency of 30–60 kHz, that is about 26.7–13.3 ms. This is last-resort
stall recovery, not a two-missed-tick deadline. The last torque command can
remain applied until reset begins.

Startup captures `RCC_CSR.IWDGRSTF` before clearing reset flags. After a
watchdog reset it overrides persisted `axis.enabled`, latches the fault,
and rejects enable requests until the fault is cleared. Recover with:

```text
fault clear
enable
```

Clearing the fault alone does not re-enable motion. The usual hardware
enable and other fault checks still apply. The latch is in RAM, not flash;
a subsequent ordinary reset clears it, as with other faults. This is not
a persistent crash log. A repeatable startup failure can still cause a
reset loop rather than a serviceable console.

The debugger-freeze bit is set before starting the IWDG. Halting the CPU
through SWD freezes the watchdog; merely attaching a debugger does not.
**Halting also leaves the last output applied.** Debug with the drive
inhibited; debugger freeze is a development aid, not a motor safety.

## Reset must be electrically safe

F103 torque PWM pins become inputs during reset. RC filters can retain
the previous command. The active-high true-zero clamp therefore needs an
external pull-up (or equivalent reset-safe drive inhibit) that asserts it
while the MCU GPIO is high-impedance. Check that the actual switch circuit
honors this polarity and power sequencing.

PB4 is the active-low drive-enable output. Add an external pull-up,
usually 10 kΩ to 3.3 V, so reset disables the drive. PB4 resets as NJTRST
with a weak internal pull-up; firmware preloads HIGH before taking GPIO
control. Use SWD only: a JTAG debugger could drive NJTRST LOW and enable
the drive. PB13 is now the active-low, open-drain fault output; PB14 is
the signal-busy debug output. These assignments and reset-time behavior
are **not yet bench-validated**.

GPIO initialization preloads the clamp asserted before selecting output
mode. Startup keeps it asserted until a normal output write; watchdog
recovery instead keeps asserting it through the fault path. Software alone
cannot make the interval before GPIO initialization safe.

## Flash operations

Flash erase/program stalls can exceed the running timeout. Configuration
save and erase temporarily select a **250 ms nominal** timeout, disable
the drive, and assert the zero clamp. Normal control output writes cannot
release that clamp while the flash operation is active. Control ticks also stop feeding the
watchdog during this window, so a stuck flash operation remains bounded.
Completion restores the 20 ms timeout; the next normal output write may
release the clamp if no fault is latched. The next control tick restores
drive enable only if normal operation or a learn/test pulse needs it.

This deliberately interrupts torque during save/erase. Do not save a
configuration during motion. The 250 ms setting is about 167–333 ms across
the same LSI bounds. Recovery startup uses this longer allowance too,
including USB initialization, before switching to the running timeout.

## Validation

Host checks:

```sh
pio run -d firmware -e analog_servo_f103 -e analog_servo
pio test -d firmware -e native
PYTHONPATH=tools python -m unittest tools.test_watchdog tools.test_monitor_frame tools.test_sigrok_monitor
```

Before enabling a real drive:

- Measure the interval from the last refresh to reset, and confirm the
  clamp stays asserted and PB4 stays HIGH throughout reset and startup.
- Stop the control timer and separately hang the control ISR or mask
  interrupts. Each must reset into `watchdog_reset` with USB available.
- Repeat with persisted `axis.enabled=1`. Neither fault clear alone nor an
  enable request made before fault clear may restart motion.
- Confirm disabled/faulted operation remains serviceable without resets.
- Halt through SWD longer than the timeout, then resume. Confirm the
  watchdog freezes only while halted.
- Exercise configuration save and erase, including repeated operations,
  and verify both the clamp and restoration of the running timeout.
