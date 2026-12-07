# PCB debugger architecture

Goal: pick a pad in KiCad and have the gantry put the probe on that pad on the
real board, wherever the board sits on the bed.

```
 KiCad PCB editor ──IPC API──┐
 or .kicad_pcb file ─────────┤
                             ▼
 ┌──────────────── host (PC now, embedded Linux later) ────────────────┐
 │ kicad_live.py / kicad_board.py   pad -> board coords (mm, Y down)   │
 │ transform.py                     board coords -> machine coords     │
 │ planner.py                       calibration, travel checks,        │
 │                                  lift -> move -> touchdown          │
 │ gantry_link.py                   G-code over serial, one at a time  │
 │ cli.py                           prompts, KiCad selection, buttons  │
 └──────────────────────────────┬──────────────────────────────────────┘
                     G0/G28/M401/M402/M114 ▲ ok / error / BUTTON
                                ▼          │
 ┌───────────────────────── Uno firmware ──────────────────────────────┐
 │ serial_console.c   G-code + legacy commands                         │
 │ gantry.c           homing, moves, jog, probe state, interlocks      │
 │ motion_planner.c   step timing and ramps                            │
 │ joystick.c         jog + button (home when unhomed, else BUTTON)    │
 └─────────────────────────────────────────────────────────────────────┘
```

## Assessment of the proposed design

The split is right: the PC knows the board and the MCU knows the machine.
These choices from the proposal were kept as they were:

- **Two-fiducial calibration by jogging.** Two points fix rotation and offset,
  which is all a rigid board on a flat bed can do. The fit also reports how
  far apart the fiducials ended up on the machine compared with on the board.
  That ratio should be 1.000. A different value points to a wrong steps/mm
  setting or a jog to the wrong pad.
- **MCU owns motion and the probe.** Real-time step generation, homing and
  probe interlocks belong on the MCU. The host can crash or lag without
  putting the board at risk.
- **G-code between host and MCU.** It keeps the link readable and testable,
  and an embedded Linux host can drive it the same way.

These changes were made to fill gaps in the proposal:

1. **Mirroring.** KiCad's Y axis points down. A board lying face-up on a
   right-handed gantry is a mirror image of the KiCad view. Two fiducials
   cannot detect this, because a mirrored fit places both fiducials exactly
   too, and only the other pads land wrong. Mirroring is therefore a setting
   (`--side top|bottom`). With **three or more fiducials the host detects it
   automatically** and reports a fit error per fiducial. Use a third fiducial
   when the board has one.
2. **Probe interlock in firmware, not just in the host.** The firmware refuses
   G0, G28 and joystick jogs while the probe is down, and raises the probe on
   any fault. The host's "lift before moving" is the normal path. The
   firmware guarantees it even if the host misbehaves.
3. **Joystick button meaning.** Previously the button always homed. Now it
   homes only when the machine is unhomed. Once homed, it sends
   `BUTTON X= Y=` to the host, which uses it to record fiducial positions
   and to confirm touchdown.
4. **Completion semantics.** Motion G-codes reply `ok` only when the motion
   (or servo settle) finishes, so "move done → ask user → touch down" can't
   race. `M112` reports the aborted command's error before its own `ok`.
5. **Naming.** The firmware already has a `motion_planner.c` (step ramps), so
   the host-side component is `planner.py` ("probe planner") to avoid two
   different "motion planners".
6. **Simulator.** `make sim` runs the real firmware logic on the PC over a
   pseudo-terminal, so the whole host stack is tested without hardware.

## Limits to know about

- **Calibration accuracy is set by how precisely you jog.** One step is
  0.025 mm, but aligning a raised probe tip over a pad by eye has parallax.
  Look straight down when aligning. A small camera or a "hover" servo
  position just above the board would be a worthwhile next step.
- **Probe offset cancels out** because the same tip is used for calibration
  and probing. If you ever calibrate with a different pointer (a crosshair
  or camera), add a fixed tip offset in `planner.py`.
- **Machine coordinates are 0 to the travel limits** (230 × 255 mm as configured). The
  host checks each target before sending it, and the firmware checks again.
  Keep `--travel` in step with `gantry_config.h`.
- **Live KiCad selection is not tested against a running KiCad.**
  `kicad_live.py` uses the kicad-python IPC API (KiCad 10.0.6 or later). Its calls were
  checked against the kicad-python 0.9.3 source, but it has not been run
  against a live KiCad. Typed `REF:PAD` lookups from a `.kicad_pcb` file
  are tested. That parser matches KiCad's own pad positions on all 19
  bundled demo boards (19,069 pads).
- **The probe servo has no feedback.** "Down" means the servo was commanded
  down and the settle time has passed.

## Host setup

The host needs Python 3.10 or later and pyserial. Live KiCad mode also needs
kicad-python. On Ubuntu:

    sudo apt install python3-venv
    python3 -m venv ~/pcbdebugger-venv
    ~/pcbdebugger-venv/bin/pip install -e host[live]

KiCad: open the board in the PCB editor and enable
Preferences > Plugins > Enable KiCad API.

## Using it

    cd host
    python3 -m pcbdebugger --port /dev/ttyACM0 --board ../myboard.kicad_pcb
    python3 -m pcbdebugger --port /dev/ttyACM0 --live      # follow KiCad selection

    pcb> home
    pcb> calibrate                 # select/type each fiducial, jog, press the button
    pcb> R12:2                     # or click the pad in KiCad (--live)
    Over R12:2 at machine X=41.275 Y=63.900
    Touch down on R12:2? [Enter or joystick button = yes, n = no]
    Probe down on R12:2.
    pcb> C3:1                      # lifts, moves, asks again

The calibration is saved to `gantry_calibration.json` and reloaded on the
next start. Run `calibrate` again whenever the board moves. Ctrl+C during a
move is an emergency stop.

## Tests

    make sim                                    # in the firmware folder
    cd host && python3 -m unittest discover -s tests -t .

The unit tests cover the fit and the `.kicad_pcb` parser. The end-to-end
tests run against the simulator. They cover homing, calibration with the
joystick button, moving to and touching down on a pad, the probe-down
interlocks, emergency stop during a move, and the CLI driven through stdin.
