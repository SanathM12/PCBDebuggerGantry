#!/usr/bin/env python3
"""Pen-and-paper repeatability tests for the gantry.

Tape a pen to the probe arm so M401 (probe down) presses it onto taped-down
paper. The probe goes down at every point the gantry reaches: each test
returns to one target point and dots it, and also dots each corner or approach
point on the way. A tight cluster at each point means good repeatability.
Measure the spread with calipers. Use --target-only to dot only the target.

Tests (--test):
  return    Move to a different far corner, return to the target, dot.
            Spread = return-to-point repeatability. Run this one first.
  backlash  Approach the target from -X, +X, -Y and +Y in turn, dot each time.
            The script pauses after each dot so you can label it. The gap
            between the -X and +X dots is X backlash, and likewise for Y.
  homing    Re-home (G28), go to the target, dot.
            Spread = home switch repeatability.
  speed     Run --moves fast corner-to-corner moves, return to the target, dot.
            Dots drifting cycle after cycle = lost steps at that feed.

Examples:
  python3 tools/repeatability_test.py /dev/ttyACM0
  python3 tools/repeatability_test.py /dev/ttyACM0 --test speed --feed 1500 --moves 20
  python3 tools/repeatability_test.py /dev/ttyACM0 --test backlash --target 50 50
  python3 tools/repeatability_test.py /dev/ttyACM0 --no-dot --pause   # dry run, no pen

Press Ctrl+C at any time: the script sends M112, which stops the motors and
lifts the probe (the machine then needs homing again).
"""

import argparse
import sys
import time

import serial

BAUD_RATE = 115200
COMMAND_TIMEOUT_S = 60.0  # Homing from the far end of a 350 mm rail takes ~35 s.


class GantryError(Exception):
    pass


class Gantry:
    def __init__(self, port, verbose):
        self.verbose = verbose
        try:
            self.serial = serial.Serial(port, BAUD_RATE, timeout=0.1)
        except serial.SerialException as exc:
            sys.exit(f"Could not open {port}: {exc}")
        # Opening the port resets the Uno; wait for the firmware banner.
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            line = self._readline()
            if line.startswith("READY"):
                break
        self.serial.reset_input_buffer()

    def _readline(self):
        return self.serial.readline().decode("utf-8", errors="replace").strip()

    def send(self, command):
        """Send one G-code line and wait for ok (motion commands finish first)."""
        if self.verbose:
            print(f"    -> {command}")
        self.serial.write((command + "\n").encode("ascii"))
        deadline = time.monotonic() + COMMAND_TIMEOUT_S
        while time.monotonic() < deadline:
            line = self._readline()
            if not line:
                continue
            if self.verbose:
                print(f"    <- {line}")
            if line == "ok":
                return
            if line.startswith("error"):
                raise GantryError(f"{command}: {line}")
            # Anything else (POS, BUTTON reports) is informational.
        raise GantryError(f"{command}: no reply within {COMMAND_TIMEOUT_S:.0f} s")

    def move(self, x, y, feed):
        self.send(f"G0 X{x:.3f} Y{y:.3f} F{feed:.0f}")

    def emergency_stop(self):
        self.serial.write(b"M112\n")
        time.sleep(0.3)

    def close(self):
        self.serial.close()


def corners(args):
    m = args.margin
    x_max, y_max = args.travel
    return [(m, m), (x_max - m, m), (x_max - m, y_max - m), (m, y_max - m)]


def touch(gantry, args):
    """Lower the probe so the pen marks the paper, then lift it."""
    if args.no_dot:
        return
    gantry.send("M401")  # Probe down.
    if args.dwell > 0:
        time.sleep(args.dwell)
    gantry.send("M402")  # Probe up.


def go(gantry, args, x, y):
    """Move to a point on the way to the target, marking it unless --target-only."""
    gantry.move(x, y, args.feed)
    if not args.target_only:
        touch(gantry, args)


def dot(gantry, args, x, y, label):
    """Move to the target and mark it."""
    gantry.move(x, y, args.feed)
    touch(gantry, args)
    print(f"  dot: {label}")
    if args.pause:
        input("    Press Enter to continue...")


def run_return(gantry, args, tx, ty):
    points = corners(args)
    for cycle in range(1, args.cycles + 1):
        cx, cy = points[(cycle - 1) % len(points)]
        go(gantry, args, cx, cy)
        dot(gantry, args, tx, ty, f"cycle {cycle}/{args.cycles}, came from ({cx:g}, {cy:g})")


def run_backlash(gantry, args, tx, ty):
    d = args.approach
    sides = [("-X", tx - d, ty), ("+X", tx + d, ty), ("-Y", tx, ty - d), ("+Y", tx, ty + d)]
    for cycle in range(1, args.cycles + 1):
        for name, ax, ay in sides:
            go(gantry, args, ax, ay)
            print(f"  approached from {name} side")
            dot(gantry, args, tx, ty, f"cycle {cycle}/{args.cycles}, from {name}")
            if not args.pause and not args.no_dot:
                input("    Label this dot, then press Enter...")


def run_homing(gantry, args, tx, ty):
    for cycle in range(1, args.cycles + 1):
        gantry.send("G28")
        dot(gantry, args, tx, ty, f"cycle {cycle}/{args.cycles}, after re-homing")


def run_speed(gantry, args, tx, ty):
    points = corners(args)
    a, b = points[0], points[2]  # Opposite corners: the longest diagonal.
    for cycle in range(1, args.cycles + 1):
        for i in range(args.moves):
            x, y = (b if i % 2 == 0 else a)
            go(gantry, args, x, y)
        dot(gantry, args, tx, ty, f"cycle {cycle}/{args.cycles}, after {args.moves} moves at F{args.feed:.0f}")


TESTS = {"return": run_return, "backlash": run_backlash, "homing": run_homing, "speed": run_speed}


def check_args(parser, args):
    x_max, y_max = args.travel
    tx, ty = args.target if args.target else (x_max / 2, y_max / 2)
    if not (0 <= tx <= x_max and 0 <= ty <= y_max):
        parser.error(f"target ({tx}, {ty}) is outside the travel 0-{x_max} x 0-{y_max} mm")
    if 2 * args.margin >= min(x_max, y_max):
        parser.error("margin is too large for the travel")
    if args.test == "backlash":
        d = args.approach
        if tx - d < 0 or tx + d > x_max or ty - d < 0 or ty + d > y_max:
            parser.error("target is too close to the edge for the backlash approach distance")
    if not 60 <= args.feed <= 1500:
        parser.error("feed must be 60-1500 mm/min (the firmware limit)")
    return tx, ty


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", nargs="?", default="/dev/ttyACM0",
                        help="serial port (default: /dev/ttyACM0)")
    parser.add_argument("--test", choices=TESTS, default="return",
                        help="which test to run (default: return)")
    parser.add_argument("--cycles", type=int, default=10,
                        help="number of dots after the reference dot (default: 10)")
    parser.add_argument("--target", type=float, nargs=2, metavar=("X", "Y"),
                        help="point to return to, in mm (default: centre of travel)")
    parser.add_argument("--travel", type=float, nargs=2, metavar=("X", "Y"),
                        default=(230.0, 255.0),
                        help="machine travel in mm, as set in gantry_config.h (default: 230 255)")
    parser.add_argument("--margin", type=float, default=5.0,
                        help="distance of the far corners from the travel edges, mm (default: 5)")
    parser.add_argument("--feed", type=float, default=1500.0,
                        help="feed rate in mm/min, 60-1500 (default: 1500)")
    parser.add_argument("--moves", type=int, default=20,
                        help="speed test: fast moves per cycle (default: 20)")
    parser.add_argument("--approach", type=float, default=20.0,
                        help="backlash test: approach distance in mm (default: 20)")
    parser.add_argument("--dwell", type=float, default=0.0,
                        help="extra seconds to hold the pen down per dot (default: 0)")
    parser.add_argument("--no-home", action="store_true",
                        help="skip the initial G28 (the machine must already be homed)")
    parser.add_argument("--target-only", action="store_true",
                        help="mark only the target, not the corners and approach points")
    parser.add_argument("--no-dot", action="store_true",
                        help="move only, never lower the probe (dry run)")
    parser.add_argument("--pause", action="store_true",
                        help="wait for Enter after every dot")
    parser.add_argument("-v", "--verbose", action="store_true",
                        help="print every command and reply")
    args = parser.parse_args()
    tx, ty = check_args(parser, args)

    gantry = Gantry(args.port, args.verbose)
    start = time.monotonic()
    try:
        gantry.send("M402")  # Make sure the probe is up before anything moves.
        if not args.no_home:
            print("Homing...")
            gantry.send("G28")
        print(f"Test '{args.test}': target ({tx:g}, {ty:g}) mm, F{args.feed:.0f}, "
              f"{args.cycles} cycles")
        dot(gantry, args, tx, ty, "reference")
        TESTS[args.test](gantry, args, tx, ty)
        gantry.move(tx, ty, args.feed)
    except GantryError as exc:
        gantry.emergency_stop()
        sys.exit(f"\nStopped: {exc}")
    except KeyboardInterrupt:
        gantry.emergency_stop()
        sys.exit("\nInterrupted: sent M112 (motors stopped, probe up, homing needed).")
    finally:
        gantry.close()

    print(f"Done in {time.monotonic() - start:.0f} s. "
          "Measure the spread of the dots: a single dot-sized cluster means "
          "repeatability is within the pen width.")


if __name__ == "__main__":
    main()
