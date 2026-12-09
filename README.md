# PCBDebugger

An XY gantry that probes PCB pads selected in KiCad. After calibrating on the
board's fiducials, you click a pad in KiCad and an Arduino-driven probe moves to
that pad on the real board, then touches down when you confirm. It works
wherever the board sits on the bed.

## How it works

1. **Calibrate.** Jog the probe over two or more fiducial pads with the joystick
   and press its button on each. The host fits the board's rotation and offset
   on the bed. With three or more fiducials it also detects a mirrored board.
2. **Pick a pad.** Click it in the KiCad PCB editor, or type it in the CLI
   (`R12:2`).
3. **Probe.** The host converts the pad to machine coordinates, lifts the
   probe, moves the gantry, and asks you to confirm before lowering the probe.
   Picking another pad lifts the probe and repeats.

## Software architecture

```mermaid
flowchart TB
    subgraph KiCad
        live["PCB editor<br/>(IPC API, live selection)"]
        file[".kicad_pcb file"]
    end

    subgraph Host["Host: Python (PC now, arm64 embedded Linux in progress)"]
        pads["kicad_live.py / kicad_board.py<br/>pad → board coords (mm)"]
        transform["transform.py<br/>board → machine coords"]
        planner["planner.py<br/>calibration, travel checks,<br/>lift → move → touchdown"]
        link["gantry_link.py<br/>G-code over serial"]
        cli["cli.py<br/>prompts, selection, buttons"]
    end

    subgraph MCU["Arduino Uno firmware (bare-metal C)"]
        console["serial_console.c<br/>G-code parser"]
        gantry["gantry.c<br/>homing, moves, jog,<br/>probe state, interlocks"]
        motion["motion_planner.c<br/>step timing, ramps"]
        joystick["joystick.c<br/>jog + button"]
        board["board.c<br/>pins, timers, UART, servo"]
    end

    live --> pads
    file --> pads
    pads --> cli
    cli --> planner
    planner --> transform
    planner --> link
    link -- "G0 / G28 / M401 / M402 / M114" --> console
    console -- "ok / error / BUTTON" --> link
    console --> gantry
    joystick --> gantry
    gantry --> motion
    gantry --> board
```

The host knows the board and the MCU knows the machine.

| Layer | Responsibility |
|---|---|
| **KiCad readers** | Get pad positions from the running PCB editor (KiCad 10.0.6 or later) or from a `.kicad_pcb` file. |
| **Transform** | Least-squares rigid fit from fiducials. Maps KiCad coordinates (Y down) to machine coordinates. |
| **Probe planner** | Holds the calibration, rejects targets outside travel, and sequences lift → move → touchdown. |
| **Gantry link** | Sends one G-code line at a time and waits for `ok`. A background reader catches joystick `BUTTON` reports. |
| **Firmware** | Step generation, homing, jogging and probe servo control. While the probe is down it refuses all XY motion, and any fault raises the probe. |

### Serial protocol

The serial link runs at 115200 baud, 8N1, and each line ends in a newline.
Motion commands reply only after the motion finishes.

| Command | Action |
|---|---|
| `G28` | Home X, then Y |
| `G0 X.. Y.. F..` | Absolute move in mm, feed in mm/min (60–1500) |
| `M401` / `M402` | Lower / raise the probe |
| `M280 S<us>` | Servo tuning: hold the arm at a pulse width (blocks XY motion until `M402`) |
| `M114` | Report `POS X=.. Y=.. PROBE=up/down HOMED=0/1` |
| `M112` | Emergency stop (drivers off, probe up, rehome required) |

The firmware also sends `BUTTON X=.. Y=..` on its own whenever the joystick button is pressed on a homed machine.
The full command set is in [docs/FIRMWARE.md](docs/FIRMWARE.md).

## Folder structure

```
PCBDebugger/
├── Makefile              Firmware build, flash, simulator, clean
├── Inc/                  Firmware headers
│   └── gantry_config.h   Steps/mm, travel, speeds, joystick, servo pulses
├── Src/                  Firmware sources
│   ├── main.c            Main loop
│   ├── board.c           ATmega328P pins, timers, UART, servo (Timer2)
│   ├── gantry.c          Homing, moves, jogging, probe state machine
│   ├── motion_planner.c  Coordinated XY steps with acceleration ramps
│   ├── serial_console.c  G-code and bench commands
│   └── joystick.c        Analog jog and button handling
├── sim/
│   └── sim_board.c       PC stand-in for board.c (pseudo-terminal simulator)
├── host/                 Python host software
│   ├── pcbdebugger/
│   │   ├── cli.py          Interactive command line
│   │   ├── planner.py      Calibration and probe sequencing
│   │   ├── transform.py    Board → machine coordinate fit
│   │   ├── gantry_link.py  Serial G-code client
│   │   ├── kicad_board.py  .kicad_pcb parser
│   │   └── kicad_live.py   KiCad IPC live selection
│   ├── tests/            Unit and simulator end-to-end tests
│   └── pyproject.toml
├── embedded/             Buildroot BR2_EXTERNAL tree for the arm64 Linux host (QEMU)
│   ├── configs/          pcbdebugger_qemu_aarch64_defconfig
│   ├── package/          pcbdebugger Python package recipe
│   ├── run-qemu.sh       Boot the image with the Uno passed through over USB
│   └── board/            Kernel config fragment and rootfs overlay
├── tools/
│   ├── send_commands.py  Bench script for TEST moves
│   └── repeatability_test.py  Pen-and-paper repeatability, backlash, homing and speed tests
└── docs/
    ├── ARCHITECTURE.md   Design decisions and limits
    ├── FIRMWARE.md       Wiring, bench commands, servo and joystick setup
    └── PROGRESS.md       Bring-up log, current settings and next steps
```

## Hardware

- Arduino Uno R3 with a CNC Shield V3 and two A4988 drivers (1/8 microstepping)
- Two stepper axes with normally closed home switches (D9, D10)
- Analog joystick with push button (A0, A1, A2)
- Hobby servo for the probe arm on D11. Power it from its own 5 V supply.

Wiring tables are in [docs/FIRMWARE.md](docs/FIRMWARE.md).

## Getting started

### Prerequisites

On Ubuntu or Debian:

```bash
sudo apt install gcc-avr binutils-avr avr-libc avrdude make python3-venv
```

KiCad 10.0.6 or later is needed for live pad selection.

### Build and flash the firmware

```bash
make                              # build gantry-uno.hex
make flash PORT=/dev/ttyACM0      # upload to the Uno
make rebuild                      # clean build
```

Before the first powered move, set your machine's values in
`Inc/gantry_config.h`: steps/mm, travel, home directions and the servo
up/down pulse widths.

### Install the host software

```bash
python3 -m venv .venv
.venv/bin/pip install -e "host[live]"     # drop [live] if you won't use KiCad live mode
```

For live mode, open the board in the KiCad PCB editor and enable
**Preferences → Plugins → Enable KiCad API**.

## Usage

Start the CLI with a board file, or follow the selection in KiCad:

```bash
.venv/bin/pcbdebugger --port /dev/ttyACM0 --board myboard.kicad_pcb
.venv/bin/pcbdebugger --port /dev/ttyACM0 --live
```

A typical session:

```
pcb> home
pcb> calibrate
Fiducial 1: select it in KiCad or type REF[:PAD]: FID1
Jog the probe tip over FID1, then press the joystick button ...
Fiducial 2: select it in KiCad or type REF[:PAD]: FID2
Jog the probe tip over FID2, then press the joystick button ...
Fiducial 3: ..., or press Enter to finish:
Calibrated: rotation 2.914 deg, offset (41.200, 118.375) mm, mirror_y=True
pcb> R12:2                        # or click the pad in KiCad
Over R12:2 at machine X=41.275 Y=63.900
Touch down on R12:2? [Enter or joystick button = yes, n = no]
Probe down on R12:2.
pcb> C3:1                         # lifts, moves, asks again
```

| Command | Action |
|---|---|
| `calibrate [PAD PAD ...]` | Record fiducials by jogging (2 or more; 3 detects mirroring) |
| `PAD` or `goto PAD` | Move over a pad and ask to touch down |
| `down` / `up` | Lower / raise the probe |
| `home`, `status`, `pads REF` | Home, show state, list a footprint's pads |
| `stop` | Emergency stop (Ctrl+C during a move does the same) |

Useful options:

| Option | Purpose |
|---|---|
| `--side bottom` | Probe the bottom side (flips the board) |
| `--travel X Y` | Machine travel in mm (match `gantry_config.h`) |
| `--feed MM_MIN` | Travel speed |
| `--cal FILE` | Calibration file to load and save (default `gantry_calibration.json`) |
| `--fresh` | Ignore the saved calibration |
| `-v` | Print serial traffic |

## Simulator and tests

The simulator compiles the real firmware logic for the PC and exposes it as a
serial port, so the whole stack runs without hardware:

```bash
make sim
./build/gantry-sim                 # prints e.g. SIM PORT /dev/pts/3
.venv/bin/pcbdebugger --port /dev/pts/3 --board myboard.kicad_pcb
echo '!J 1023 512' > /dev/pts/3    # deflect the joystick (+X)
echo '!J 512 512'  > /dev/pts/3    # center it
echo '!B'          > /dev/pts/3    # press the joystick button
```

Run the tests:

```bash
make sim
cd host && python3 -m unittest discover -s tests -t .
```

The suite covers the coordinate fit and the KiCad parser. It also runs
end-to-end against the simulator: homing, calibration with the joystick
button, probing pads, the probe-down interlocks, emergency stop, and the CLI.

## Status

- [x] Firmware: homing, coordinated moves, jogging, G-code, probe servo, interlocks
- [x] Host: KiCad pad reading, fiducial calibration, probe sequencing, CLI
- [x] Simulator and automated tests
- [x] Hardware bring-up: limit switches, homing, servo, joystick, steps/mm
- [ ] Repeatability: about 2 mm drift over long runs (see [docs/PROGRESS.md](docs/PROGRESS.md))
- [x] Full workflow on the real machine: calibrate, select pad, move, touch down
- [ ] Touchdown accuracy: small offset from calibration, with laser aiming planned (see [docs/PROGRESS.md](docs/PROGRESS.md))
- [ ] Live KiCad selection tested against a running KiCad
- [ ] Stiffer structure: the arm droops at the ends of travel (see [docs/PROGRESS.md](docs/PROGRESS.md))
- [ ] Measurement capture at each probed pad
- [ ] Embedded Linux host: Buildroot image for a QEMU arm64 board builds and boots from `embedded/`, gantry over USB passthrough not tested yet (see [docs/PROGRESS.md](docs/PROGRESS.md))

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the design decisions and
known limits, and [docs/PROGRESS.md](docs/PROGRESS.md) for the bring-up log and
planned improvements.
