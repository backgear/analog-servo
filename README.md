# analog-servo

Closed-loop analog torque-command servo controller firmware. Takes
either step/dir pulses, a high-level velocity command, or an analog
velocity input, runs a cascaded position(P)→velocity(PI) loop, and
drives an external torque amplifier (or a low-voltage motor directly)
via DAC analog output on NUCLEO-L152RE, or RC-filtered PWM on an
STM32F103C8T6 Blue Pill.

This project is aimed at people that want to tinker, learn, and either
keep old servos out of the landfill or try out topologies that might not
be well-supported by existing manufacturers.

![Bench telemetry: a sharp position step and a triangular velocity ramp, commanded vs. actual](assets/telemetry-demo.png)

![Simulated (not a bench capture): Mode A (step/dir) tracking a synthetic pulse train, clean vs. with short-term timing jitter injected](assets/stepdir-pulse-demo.png)

![Simulated: Mode A tracking an ACCELERATING synthetic pulse train, clean vs. jittered](assets/stepdir-ramp-demo.png)

![Simulated: velocityFilterShift vs. torque chatter -- a mild improvement at shift=1, a destabilizing trap at shift=3 with this gain set](assets/stepdir-filter-shift-demo.png)

![Simulated, PROTOTYPE -- not current production behavior: no feedforward (today's Mode A) vs. raw vs. smoothed velocity feedforward, hardest (fast jittered ramp) scenario, zero-lag toy plant](assets/stepdir-feedforward-demo.png)

![Simulated, PROTOTYPE, same comparison but against a plant with real inertia + amplifier bandwidth lag + friction (gains hand-tuned for it) -- actual velocity visibly tracks the ramp in real time with feedforward instead of lagging it, at nearly no extra torque chatter](assets/stepdir-feedforward-realistic-plant-demo.png)

![Simulated, representative -- not measurements of any specific real machine: two named mechanisms (NEMA 23 lead-screw mill X-axis with a Lovejoy coupling and magnetic cogging; treadmill motor spindle with a belt coupling and brushed-DC commutation ripple instead) tracking the same ramped/jittered pulse train, each with its own hand-tuned gains](assets/stepdir-machine-presets-demo.png)

For plots using an external **simmy** checkout and the current `Control.c`, run
`python3 tools/simmy_plot.py --simmy-dir ~/simmy` or
`pio run -d firmware -e native -t simmy`. See [SIMULATION.md](SIMULATION.md)
for setup, parameters, PlatformIO dependency options, and simulation limits.
`python3 tools/simmy_report.py` (or `pio run -d firmware -e native -t simmy-report`)
compares baseline, tracking-focused and balanced tunes over a full stop/hold/reverse
sequence, with separate experimental velocity/acceleration feedforward cases.
It writes `.cache/simmy-report/report.md`, scored data and comparison plots.
`python3 tools/simmy_stop_report.py` investigates stopping with encoder-delta
feedback and an opt-in pulse-idle gain schedule; its report keeps the remaining
motor/load settling failures explicit. See SIMULATION.md for the limits.
These outputs are synthetic, not bench-validated.

These six are all generated, not captured -- see `tools/stepdir_pulse_demo.py`
(regenerate all six in place after a `Control.c` change with
`python3 tools/stepdir_pulse_demo.py`, no arguments needed). The feedforward
pair is a prototype, not what Mode A actually does today: they explore
feeding `Control.c`'s existing feedforward path (already used by Mode B/C)
from Mode A too. The zero-lag-plant version shows a real tradeoff (less lag,
more chatter); adding realistic plant dynamics and re-tuning the gains for
them removes most of that tradeoff -- smoothed feedforward ends up clearly
better on both lag and chatter. See
`firmware/test/test_stepdir_control/test_stepdir_control.c`'s PROTOTYPE
sections for the numbers and the gain-retuning caveat (a gain set tuned for
one plant is not expected to stay stable against a different one).

The two named-machine presets (`firmware/test/support/MachinePresets.h`)
are representative ratios, not measurements of any specific NEMA 23 or
treadmill motor -- see that file's header comment for the reasoning behind
each parameter. Worth calling out honestly rather than cropping out of the
image: the treadmill preset's torque trace shows a repeating sawtooth/
chatter pattern once it reaches cruise speed -- a genuine stick-slip limit
cycle from combining load-side stiction with a compliant belt coupling, not
a rendering artifact. It still stays within this sim's bounded-error/no-
clamp-pegging bar (see the PROTOTYPE tests), but it's a reminder that
"stable by that bar" and "smooth" aren't the same thing -- exactly the kind
of distinction a real bench rig would be needed to confirm either way.
The NEMA 23 preset's load also carries a one-off "speed bump" -- a
localized patch of extra friction (a dusty/less-greased section of way,
not a recurring effect like cogging) -- visible as the single larger
torque/velocity spike around t=1.3s in that panel, distinct from the
regular stick-slip ripple either side of it.

**Q: Is this going to produce better results than a Teknic Clearpath?**
A: No, almost certainly not.

**Q: Is it going to be cheaper than a Clearpath?**
A: Only if your time is free.

**Q: Why not use SimpleFOC or something else off-the-shelf?**
A: I had an existing board sitting in my garage for years, uninterested
in fighting toolchain issues, open bugs, and supply voltage limitations.
This project decouples the control from the drive so you hopefully don't
need to learn everything all at once.

**Q: What hardware do I need to try this?**
A: A NUCLEO-L152RE or STM32F103C8T6 Blue Pill, a quadrature encoder,
and a torque-command amplifier. The L152 has an on-chip DAC; the F103
needs external RC filters on its PWM outputs. The L152 can also drive a
small low-voltage motor directly from its DAC (see the examples below).

## Build and validation

```sh
pio test -d firmware -e native
pio run -d firmware -e analog_servo       # NUCLEO-L152RE
pio run -d firmware -e analog_servo_f103  # STM32F103C8T6
pio run -d firmware -e analog_servo_l152_small  # L152, 32K RAM, 128K or 256K flash
python -m unittest discover -s tools -p 'test_*.py' -v
```

CI runs native and host-tool tests and builds both boards. These checks
catch logic and build regressions; they do not verify wiring, USB reset
behavior, output filtering, or closed-loop stability on a motor.

F103 boot, composite USB enumeration, warm-reset re-enumeration, and
flash-address correction have been checked on hardware. Later motor
experiments remain separate from this board-support change. Mode A
step/dir and Mode C analog-input operation on F103 are not yet
bench-validated.

The F103 also enables a 20 ms nominal independent watchdog. A watchdog
reset boots into a latched fault with motion disabled and communications
available. This recovery path is **not yet bench-validated**; see
[watchdog operation and reset-safe wiring](firmware/WATCHDOG.md) before use.

The F103 outputs positive/negative torque PWM on PA6/PA7. The UART console
uses USART1 on PA9/PA10. Use an external ST-LINK in **SWD mode**, not JTAG,
to flash it.

| F103 pin | Function | Electrical behavior |
| --- | --- | --- |
| PB12 | Hardware enable input | Active-low, internal pull-up; HIGH requests deceleration/hold |
| PB4 | Drive enable output | Active-low, 3.3 V push-pull; HIGH disables the drive |
| PB13 | Fault output | Active-low, open-drain; requires an external pull-up |
| PB14 | Signal-busy debug output | HIGH during the test-signal branch of a control tick |

Drive enable stays LOW while internally enabled (including holding at zero
speed), or while running learn/test pulses with `axis.enabled=0`. It goes
HIGH when disabled or hard-faulted, and during F103 flash-write quiescence.
The PB12 input does not cut drive enable: deceleration/hold still needs torque.
These output assignments and drive-enable behavior are **not yet
bench-validated**. The PB4/PB13/PB14 assignments also apply to the L152.

Add an external pull-up, typically 10 kΩ to 3.3 V, on PB4 so reset keeps the
drive disabled. PB4 resets as NJTRST with a weak internal pull-up. Firmware
preloads HIGH before taking GPIO control and disables JTAG while retaining
SWD on PA13/PA14. Do not connect a JTAG debugger's NJTRST signal to this
pin: it could assert drive enable. Check the drive's input voltage/current
requirements; this GPIO must not directly drive a 24 V enable circuit.

The flash-config page starts at `0x0800FC00` on the documented
64 KiB part. `output.trim` uses signed torque units (full scale ±32767),
not raw DAC/PWM codes. Config version 4 rejects older saved records;
restore your settings and run `config save` after upgrading.

**Q: Is this safe to run unattended, on a motor that can hurt something?**
A: Read `docs/limitations.md` and `docs/primer/why-faults-matter.md`
first — this firmware has no current sensing and no way to read an
external drive's own fault output, so a wiring mistake it fails to catch
can go unnoticed until something gets hot. It is a hobby project, not a
certified safety system.

## Integrator telemetry

The binary monitor frame is 32 bytes. `velocity_integral_q16` reports the
PI integrator state in torque-command units ×65536; divide by 65536 for
the signed torque scale. This is internal controller state, not measured
current or torque. Update host decoders with the firmware: the former
28-byte fixed-layout decoder cannot read this stream. `monitor schema`
describes the current offsets. History storage grows by 1,200 bytes.
This isolated telemetry change passes native and synthetic tests but is
not yet bench-validated on either board.

## Two worked examples

Written up in `docs/examples/` (not yet part of this first published
version — see *Repo map* below):

- `sm232-tq10.md` — the low-inertia case: a Parker SM232A motor through
  an OEM670T drive's TQ10 torque-command card. Bench-validated,
  confirmed tune, 64ms settle / ~1ct overshoot.
- `brushed-dc-magnetic-encoder.md` — the high-inertia case: a treadmill
  motor (large flywheel) with a magnetic encoder added, also through a
  TQ10 card. No bench time on this one yet.

## USB device name

The USB product name defaults to `default-servo` (manufacturer:
`analog-servo`). Set a name through the CLI:

```text
set device.name Kevin
get device.name
config save
```

`get device.name` returns `kevin-servo`. Reset or power-cycle the board
**after saving** to apply it to USB enumeration; merely reconnecting USB
without resetting does not apply a live edit. Hosts may cache display names.
The hardware-derived USB serial number stays unchanged.

Names accept 1–16 ASCII letters, digits, or hyphens, with no leading or
trailing hyphen. Letters become lowercase and `-servo` is appended; an
already suffixed name such as `Kevin-servo` also works. Use
`set device.name default` to restore the default name, then save and reset.

**Not yet bench-validated:** normalization/protocol tests and the firmware
build pass, but USB enumeration and flash persistence need hardware testing.
Inspect the config format versions with these read-only CLI variables
(also included in `settings` and `schema`):

```text
get config.version
get config.stored_version
```

`config.version` is the format this firmware writes (`4`).
`config.stored_version` is `4` if flash holds a valid current record, or `0`
if the record is absent, corrupt, or uses an unsupported version. These queries do not load settings or write
flash; `config defaults` only changes RAM and leaves the stored version alone.

The flash record uses the full 256-byte L152 page, including reserved space
for new fields. Old versions and corrupt records are rejected, so boot uses
firmware defaults; there is no migration. Record your tuning settings before
flashing and reapply them afterward. `config save` writes the current version.

## Repo map

- `firmware/` — the PlatformIO project. Build: `pio run -d firmware`.
  Native unit tests: `pio test -d firmware -e native`.
- `docs/` — design docs, bring-up/tuning guides, and the two examples
  above, as a Sphinx/MyST site. Written, but **not yet tracked in git**
  — held back from this first published version rather than shipped
  half-reviewed; see `AGENTS.md`.
- `tools/` — host-side Python: a live telemetry viewer, tuning search
  tools, a bench-move capture/plot pair, a generic serial console, and a
  sigrok decoder/capture script for the binary telemetry protocol.

See [`AGENTS.md`](AGENTS.md) for the project's conventions (branch
strategy, flash-config versioning, documentation house style) if you're
working on the firmware itself.
