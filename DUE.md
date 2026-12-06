# Arduino Due bring-up port

The Due can run the shared servo loop with hardware quadrature feedback,
two RC-filtered PWM outputs, and separate CLI and monitor ports on native
USB. Build it with:

```sh
pio run -d firmware -e analog_servo_due
```

**Not yet bench-validated.** This is an experimental port on `arduino-due`,
not another validated `main` target. It builds against PlatformIO Atmel SAM
8.3.0 and Arduino SAM core 1.6.12. No board has been flashed or connected to
a motor for this port. Keep the amplifier disconnected during bring-up.

## Peripheral assignments

All pin numbers below are Arduino header labels, not MCU package numbers.
All inputs are **3.3 V only**; the Due is not 5 V tolerant. Use appropriate
receivers for differential or 5 V encoder/STEP signals.

| Function | Due connection | Implementation |
| --- | --- | --- |
| Encoder A / B | D5 / D4 | PC25/TIOA6, PC26/TIOB6; TC block 2 quadrature decoder, 4x |
| Encoder index | D22 | GPIO interrupt, rising-edge latch; does not zero position |
| STEP / DIR | D26 / D27 | Rising-edge STEP interrupt samples DIR; high = up |
| Positive / negative torque PWM | D6 / D7 | PC24/PWML7, PC23/PWML6; 32 kHz hardware PWM |
| Analog velocity magnitude | A0 | AD7, free-running 12-bit ADC |
| Analog reverse | D24 | Pull-up, active low |
| Hardware enable | D25 | Pull-up, active low; open wire inhibits tracking |
| Endstop | D23 | Pull-up, active low; interrupt plus control-tick level check |
| Drive enable | D28 | Active-low push-pull; external pull-up required |
| True-zero clamp | D29 | Active high; external analog switch required |
| Tick-active / signal-busy | D30 / D31 | Diagnostic outputs |
| Fault output | D32 | Software open drain, active low; external 3.3 V pull-up |
| Brake release | D33 | Active high; external driver required |
| Status LED | D13 | Onboard LED |
| CLI / monitor | Native USB connector | CDC functions 0 / 1, each with a separate tty |

The control tick uses TC block 1, local channel 0 (TC3 IRQ), at exactly
1 kHz from MCK/2. The 84 MHz Cortex-M3 DWT counter supplies elapsed cycles
to the existing ramp generator. Control runs above USB interrupt priority.
TC block 0 remains unused. Using block 2 for quadrature avoids block 0's
D13/TIOB0 connection and its onboard LED load.

Interrupt priorities are provisional: control tick 1, GPIO inputs 2, USB 3
(lower numbers have higher urgency). The entire shared `AppControlTick()`
runs at control priority, not just feedback sampling and PWM updates. It
also runs RLS estimation, monitor frame/CRC construction, history recording,
and diagnostic snapshots. These are bounded routines, not CLI parsing or
USB transfers, but some could be deferred and their worst-case execution
time has not been measured on the Due. They delay USB and software STEP
handling while running. USB critical sections that mask interrupts can
still delay the control tick despite its priority.

Before accepting these priorities, measure tick duration and USB/STEP
latency under streaming, schema/history requests, and active tuning. A
future scheduling split should publish coherent samples to a bounded queue
for deferred work, with an explicit policy for applying delayed RLS results.
The current priority assignment is not a guarantee that deadlines are met.

`Tim4*` and `Tim3Pwm*` are legacy internal API names: they do not mean that
the SAM3X contains STM32 timers. `due_board.cpp` implements their Due side.
The controller, fault checks, ramp, motion generator, tuning code, and
binary monitor framing are shared with the STM32 builds.

### PWM, not the Due DACs

This port does **not** use DAC0/DAC1. The chip does have two 12-bit DAC
outputs, but their nominal range is VREF/6 through 5*VREF/6: about
0.55–2.75 V with a 3.3 V reference. A zero DAC code is not ground.

D6/D7 instead emit 3.3 V PWM with a 2625-clock period at 32 kHz. Commands
use duty counts 0..2624, about 11.36 bits of resolution. Zero is static
low; full command is one clock short of 100% duty. Both channels share the
carrier rate but their duty updates are not committed atomically together.
They encode positive and negative torque magnitudes, not two motor phases.

Use two external RC filters and the existing differential analog output
stage, as on the F103. Filtering trades ripple for delay; it still needs
scope measurements and loop tuning. Neither the DAC pins nor PWM pins can
directly supply a bipolar amplifier command. The external drive-disable
and true-zero hardware remain necessary, especially while resetting or
flashing. Two-phase commutation is not enabled in this environment.

### Quadrature is hardware; STEP/DIR is not yet

The TC quadrature decoder counts without an interrupt per encoder edge.
The shared encoder accumulator samples its low 16 bits each tick; net
motion must stay within +/-32767 counts per tick. Index is deliberately a
separate GPIO latch rather than the decoder's position-reset input.
No input debounce/filter threshold is configured yet.

The STM32 ETR counter plus writable direction bit has no direct equivalent
in this backend. Mode A currently uses an interrupt per STEP and samples
DIR there. Short pulses, USB interrupt masking, simultaneous edges, and
insufficient DIR setup time can lose or mis-sign steps. **No reliable
maximum STEP rate has been measured.** Do not assume the STM32 pulse-rate
capability carries over. Modes B/C avoid that particular limit, but they
also need hardware validation.

## Two serial ports on native USB

`due_usb.cpp` registers a second CDC-ACM function with PluggableUSB before
the Arduino core attaches USB. No installed framework files are patched.

- Interfaces 0/1, endpoints 1/2/3: CLI, using the core's CDC receive path.
- Interfaces 2/3, endpoints 4/5/6: binary monitor, using polled receive.
- Each function has an interface association and its own line coding.
- Bulk descriptors distinguish full-speed (64-byte) and high-speed
  (512-byte) packets, including other-speed configuration descriptors.
- Monitor commands `?`, `1`, `0` and the existing binary frames are unchanged.
  The host must assert DTR on the monitor port (pyserial normally does).

Writes do not wait for a host to read. The monitor copies a whole message
into a bounded queue before acknowledging it to `MonitorPoll`; this allows
schema replies and live frames to alternate without retaining a caller's
buffer. Busy monitor output applies backpressure and the existing live
sampler drops samples as before. CLI output has a 4096-byte queue; a host
that stops reading or requests a long burst can lose replies. CLI receive
and monitor receive work are bounded per superloop pass.

This still needs real enumeration, endpoint allocation, full-/high-speed,
disconnect/reconnect, warm-reset, schema, dump, and concurrent CLI/streaming
tests. The core's default Arduino VID/PID and product string remain;
`device.name` does not rename the USB descriptor here. Do not use those
IDs for a distributed product without arranging an appropriate identity.

The **Programming** USB connector is a separate ATmega16U2-to-UART bridge;
it is not either of these two CDC functions. The runtime port does not use
that UART.

## Upload without bossac

BOSSAC is a host uploader, not the bootloader. The SAM3X already contains
a native **ROM SAM-BA boot monitor**, reachable through UART or native USB.
It cannot be overwritten by application flashing. It is not USB DFU or
UF2, and it does not present a drag-and-drop disk.

### Preferred: ST-Link over SWD

**Do not enable a bootloader for ST-Link uploads.** ST-Link writes flash
through the debug port; neither USB connector carries the firmware image.
The environment defaults to `upload_protocol = stlink` and
`debug_tool = stlink`.

1. Disconnect the amplifier. Power the Due normally.
2. Connect ST-Link to the Due debug header by signal:

   | ST-Link signal | Due debug signal |
   | --- | --- |
   | SWDIO | SWDIO/TMS |
   | SWCLK | SWCLK/TCK |
   | GND | GND |
   | VTref, if provided | 3.3 V reference |
   | NRST, recommended | NRST |

   Check the board schematic for header orientation and the probe's own
   pinout. A pin marked 3.3 V on a cheap probe may be a power **output**, not
   VTref; do not connect two power supplies together. Never connect 5 V.
3. Run:

   ```sh
   pio run -d firmware -e analog_servo_due -t upload
   ```

The upload uses OpenOCD to program and verify the ELF, sets **GPNVM bit 1**
to select flash boot, then resets into the application. `scripts/due_upload.py`
inserts that boot-selection step before reset. Thus the same command also
covers a board left in ROM mode after ERASE or 1200-baud recovery. Do not
press ERASE as part of routine ST-Link uploads.

GPNVM1 is a nonvolatile boot setting, not an application offset. The image
starts at physical flash address `0x00080000`. If diagnosing boot selection
in an existing OpenOCD session, use `at91sam3 gpnvm show all` and
`at91sam3 gpnvm set 1`. A locked/security-protected part may need ERASE;
normal uploads do not.

Other PlatformIO probe choices include `jlink`, `atmel-ice`, and
`blackmagic`. The automatic GPNVM step here applies only to `stlink`; other
uploaders need their own boot-selection handling. The SAM3X supports SWD
and JTAG, but they require matching probe/transport configurations. None of
these hardware upload paths has been tested with this port. If an old
ST-Link firmware cannot use SWD, update its firmware rather than adding
OpenOCD workarounds.

### Native USB ROM recovery

ERASE clears flash and the boot selection; RESET then enters the ROM
monitor. A compatible SAM-BA client can program over the **Native** USB
connector without the ATmega16U2 programming bridge. Microchip/Atmel
SAM-BA tools are an alternative host-client family, but check that the
particular release supports the old SAM3X ROM protocol; a generic modern
SAM-BA install is not a guaranteed drop-in replacement. This path is not
yet tested here.

The Arduino core also retains its normal CLI-port 1200-baud close action,
which clears the boot-flash selection and resets into ROM (it does not
itself erase the application). **Do not open/close the CLI at 1200
baud during a motor run.** The custom monitor port never triggers that
reset action. Recovery, erase, and debug halt all require external hardware
to hold the amplifier disabled; firmware cannot promise a safe output
while it is not executing.

A flash-resident DFU/UF2-style loader would be another project: it needs a
SAM3X implementation, reserved flash, application relocation/vector setup,
and an update/recovery policy. This port does not include one, and the
ROM SAM-BA loader does not turn into DFU by changing the host uploader.

## Watchdog

The watchdog starts in Arduino's early `watchdogSetup()` hook, before
`init()` and our application initialization. The port overrides the core's
weak **C++-linkage** hook with a strong wrapper in `due_board.cpp`, which
calls the C backend in `due_watchdog.c`. No linker script or installed-core
patch is needed. An `extern "C" watchdogSetup()` would be a different
symbol in this core and would not override the disabling default.

The SAM3X mode register is write-once after reset. We therefore use one
fixed timeout of approximately **250 ms**, both during startup and while
running, rather than the F103's short runtime/long flash windows. The
actual interval depends on slow-clock tolerance. Startup must reach a
completed control tick within that interval; no startup, USB, or superloop
code feeds the watchdog.

Only a completed `AppControlTick()` feeds it, after `WatchdogStart()` arms
that software path. A watchdog reset resets peripherals too. The early
hook captures the reset reason; the existing boot coordinator then latches
`FAULT_WATCHDOG_RESET` and leaves the axis disabled. A normal faulted tick
still feeds it, so the board remains available for diagnosis instead of
resetting repeatedly. A flash-service flag suppresses feeds and forces the
output safe; it cannot extend the fixed timeout. Config writes remain
unsupported.

The watchdog pauses while the processor is **debugger-halted**. It remains
active in idle/sleep. A halted debugger can therefore leave an output held
indefinitely: disconnect the amplifier for debugging, and keep the external
drive-enable pull-up and independently safe output hardware. A 250 ms
watchdog is not an emergency stop or a two-missed-tick detector.

Still to test on hardware: stall the control tick with the CPU running
(not a debugger halt), measure the reset interval, and confirm the next
boot reports a watchdog fault with drive enable deasserted.

## Remaining gaps and first bench checks

- `config save` and `config load` explicitly fail; defaults are available
  in RAM, but settings are lost on reset. No SAM3X flash persistence backend
  or config page reservation is implemented. Do not reuse STM32 flash code.
- `get build.id` has no retained build-ID note with the stock Due linker
  script. Firmware version is generated from git as on STM32.
- Watchdog configuration and reset recovery are implemented but not yet
  bench-validated. Debugger halt intentionally pauses the watchdog.
- PWM polarity, exact-zero behavior, RC settling, ADC scaling, encoder
  direction/counting, endstop polarity, and tick timing need measurement.
- Start with the amplifier disconnected: verify boot pin states, both USB
  ports, a synthetic quadrature source, and both PWM channels. Then test
  reset/erase with the external drive-disable pull-up and clamp hardware.
  Only connect an amplifier after that, at a deliberately limited torque.

Build checks completed: Due, L152, and F103 compile/link; the existing 352
native logic tests pass. Host checks in `tools/test_due_bringup.py` exercise
watchdog register-write policy with mocks and ST-Link command ordering.
The ELF has a strong C++ `watchdogSetup()` symbol, and the core's disabling
default is absent. These checks do not exercise SAM3X or USB hardware.

References: [SAM3X/SAM3A datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/Atmel-11057-32-bit-Cortex-M3-Microcontroller-SAM3X-SAM3A_Datasheet.pdf),
especially boot/GPNVM, TC quadrature decoding, PWM, DACC, and SWJ-DP sections;
[PlatformIO Due board](https://docs.platformio.org/en/latest/boards/atmelsam/due.html).
