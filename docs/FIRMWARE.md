# Gantry firmware (Arduino Uno R3)

The active build targets the 16 MHz ATmega328P on an Arduino Uno R3. It uses avr-gcc and avr-libc, with no Arduino core, HAL, or RTOS. The Makefile builds the custom firmware in Src and Inc. Use the Makefile for this target.

## Build and upload

On Windows, the Makefile looks for the AVR tools bundled with Arduino IDE. With make available, run:

    make all size
    make flash PORT=COM7

`make clean` deletes the build outputs. `make rebuild` cleans and builds the firmware again from scratch.

Replace COM7 with your Uno's serial port. On Linux use the appropriate device path, such as /dev/ttyACM0. Close the serial monitor before uploading. The flash target expects the Uno R3 serial bootloader. For a standalone ATmega328P without that bootloader, use an ISP programmer or install the Uno bootloader first. A standalone chip needs a 16 MHz clock for this build, plus a USB-to-UART adapter if you want the serial console.

If the bundled tools are unavailable, the Makefile falls back to the AVR tools on PATH. For a custom installation, set AVR_PREFIX to the toolchain's bin/avr- prefix and AVRDUDE to the uploader executable. Set AVRDUDE_CONFIG if your uploader needs an explicit configuration file.

## CNC Shield V3 wiring

| Signal | Uno pin | ATmega328P port |
|---|---|---|
| X STEP | D2 | PD2 |
| Y STEP | D3 | PD3 |
| X DIR | D5 | PD5 |
| Y DIR | D6 | PD6 |
| Shared active-low ENABLE | D8 | PB0 |
| X home switch | D9 | PB1 |
| Y home switch | D10 | PB2 |
| Probe servo signal | D11 | PB3 (OC2A) |

Both A4988 drivers use 1/8 microstepping. Fit M0 and M1 and leave M2 empty
under each driver, with USB and motor power disconnected. Match
GANTRY_MICROSTEPS in Inc/gantry_config.h to the hardware.

Confirm the routing on your shield revision. Connect each switch between its input (signal column) and ground (the column where every pin is connected). Set GANTRY_LIMIT_NORMALLY_OPEN in Inc/gantry_config.h to match the wiring:

| Wiring | Setting | Released | Pressed | Wire broken |
|---|---|---|---|---|
| C to NC (normally closed) | 0 | 0 | 1 | 1 (stops, fail-safe) |
| C to NO (normally open) | 1 | 0 | 1 | 0 (not detected) |

STATUS reports the values above either way. Normally closed is safer. With normally open switches, press each switch and check STATUS before homing, because a loose wire looks like a released switch. Check that ENABLE is held high during reset. Add a pull-up to the Uno's 5 V logic rail if your shield does not already hold it high.

## Analog joystick

Connect the joystick before applying motor power. Power it from the Uno's 3.3 V pin and share ground. The firmware expects a 3.3 V joystick (full deflection about 675 ADC counts, centre about 337); if you power it from 5 V instead, set `JOYSTICK_SUPPLY_MV` to 5000 in Inc/gantry_config.h.

| Kit joystick pin | Arduino Uno pin |
|---|---|
| VCC / +5V | 3.3V |
| GND | GND |
| VRx | A0 |
| VRy | A1 |
| SW | A2, optional if homing over serial |

On common CNC Shield V3 boards, the headers for A0/A1/A2 may be labeled Abort, Hold, and Resume. Confirm the labels on your shield with its pinout or a continuity check. Leave any other controls on those pins disconnected. The firmware expects an active-low SW contact and enables the Uno's pull-up on A2.

1. Center the joystick. While the gantry is unhomed, press its button once to home X and then Y, or send HOME 1 over serial. Once homed, a centered button press is reported to the host as `BUTTON X=... Y=...` instead, which the host uses to capture fiducial positions and confirm touchdown. Send G28 to rehome a homed machine. Homing works from anywhere on the axis: each axis seeks up to its full rail length (300 mm for X, 350 mm for Y).
2. After homing completes, center the joystick before jogging. Deflect the stick to move; farther deflection increases speed up to 8 mm/s per axis. Releasing the stick stops jog pulses and keeps the homed position.
4. A jog is bounded by the same travel settings as MOVE. A triggered home switch during jogging disables the motors and requires rehoming. Keep the motor power cutoff accessible during testing.

The firmware stops a jog if the joystick polling loop stops delivering samples for 100 ms. An unplugged analog signal can float; this timeout cannot detect a disconnected wire while ADC readings continue. Switch off motor power before changing joystick wiring.

## Test moves before mounting the limit switches

TEST runs without homing. With normally closed switches it requires both inputs unplugged (STATUS reports x_limit=1 and y_limit=1). With normally open switches it requires both switches released, and pressing one during a test move stops it.
The TEST command accepts one signed relative distance in millimeters and an
optional feed F in mm/s:

    TEST X=10
    TEST X=-10 F=3
    TEST Y=20 F=25

Each command moves one axis up to 20 mm. Feed defaults to 10 mm/s and accepts
values from 1 to 25 mm/s. Check actual travel at 20 mm/s before trying
25 mm/s, with enough clearance for the full move. The planner ramps up and slows down before the end. A short
move may finish before reaching the requested top speed. The firmware rounds
to a whole step and reports the commanded distance and pulse count in DONE. With
the default 1/8 microstep calibration, one pulse commands 0.025 mm. The firmware disables
the motors after each test move and keeps the gantry unhomed. STOP can interrupt
a test move. Keep both carriages clear of the ends because travel limits
cannot protect a machine with the home switches disconnected. Reconnect the
switches and use HOME for regular motion.

## Bench commands

Open the Uno USB serial port at 115200 baud, 8N1, and send CR or LF at the end of each command. Use STATUS to verify both switches before connecting motor power.

    STATUS
    HOME 1
    MOVE 2 X=10 Y=5
    MOVE 3 X=0 Y=0 F=3
    STOP

Wait for DONE after each HOME or MOVE. The initial ACK means the command was accepted. One motion command can be active at a time. HOME finds X, then Y. Start the carriages near their switches, with travel available toward and away from each switch. MOVE requires successful homing and uses absolute millimeters from the final pull-off point. F is optional, in mm/s, and defaults to 5. STOP disables the drivers and requires rehoming.

The move planner coordinates XY steps and ramps the feed for both TEST and
MOVE. Acceleration and the starting feed are set in Inc/gantry_config.h.
The regular MOVE and G0 cap is 25 mm/s (F1500), with 100 mm/s² acceleration (kept gentle so the motors don't skip steps while speeding up and braking). The defaults in Inc/gantry_config.h assume 5 full steps/mm, 1/8 microstepping (40 pulses/mm), and a 100 mm travel range per axis. Measure your travel, verify the home directions, and set steps/mm for your mechanics and microstep jumpers before running a powered move.

## G-code interface (used by the host software)

The firmware also accepts a small G-code subset. Each line gets exactly one
final reply, `ok` or `error:<reason>`. Motion commands reply only after the
motion finishes, so the host sends one line and waits.

| Command | Action |
|---|---|
| `G28` | Home X then Y. Refused while the probe is down. `X`/`Y` words are accepted and ignored: both axes always home. |
| `G0 X.. Y.. F..` / `G1` | Absolute move in mm. F is mm/min (60-1500, i.e. 1-25 mm/s) and is modal; until a command sets it, G0/G1 use F1500. A missing axis keeps its position. |
| `M401` | Lower the probe. Needs a homed, idle gantry. |
| `M402` | Raise the probe. |
| `M114` | Reply `POS X=.. Y=.. PROBE=up/down HOMED=0/1`, then `ok`. |
| `M280 S<us>` | Servo tuning: hold the arm at a pulse width (500-2500 us). Counts as probe down, so XY motion is blocked until `M402`. |
| `M112` | Emergency stop: drivers off, probe up, rehome needed. |
| `G21`, `G90`, `M400` | Accepted for compatibility (mm, absolute, already synchronous). |

While the probe is down the firmware refuses every XY motion, including
joystick jogs and homing, so the probe can never be dragged across a board.
Any fault (limit hit, stop) also raises the probe.

## Probe servo

Connect the servo signal to D11, which is the Z limit (Z+/Z-) header signal pin
on CNC Shield V3. Power the servo from a separate 5 V supply with its ground
tied to the Uno's ground; a servo stalling against a board can brown out the
Uno's USB rail. Timer2 generates the 50 Hz pulse in hardware with 16 us
resolution. Set GANTRY_PROBE_UP_US and GANTRY_PROBE_DOWN_US in
Inc/gantry_config.h with no board under the probe, starting from a down
position that stops short of the bed. To find the two values without reflashing, send `M280 S1500` and step the
value (for example S1400, S1300) while watching the arm. Note the value where
the arm is clear of your tallest parts (up) and where the tip just reaches the
bed (down), put them in the config, reflash, and send `M402` to leave tuning.
GANTRY_PROBE_SETTLE_MS is how long
M401/M402 wait for the arm before replying.

## Simulator

`make sim` builds the same gantry, console and joystick code for the PC, with
sim/sim_board.c in place of the hardware. `./build/gantry-sim` prints a
pseudo-terminal path that the host tools can open as if it were the Uno. See
the comment at the top of sim/sim_board.c for joystick and button controls.
The host test suite uses it.

