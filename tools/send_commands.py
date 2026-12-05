#!/usr/bin/env python3
"""Send TEST commands to an Arduino UNO over serial, waiting for DONE after each."""

import argparse
import sys
import time

import serial

BAUD_RATE = 115200
REPETITIONS = 5
COMMANDS = [
    "TEST X=10 F=10",
    "TEST Y=10 F=10",
    "TEST X=-10 F=10",
    "TEST Y=-10 F=10",
]


def wait_for_done(ser, timeout):
    """Read lines until one containing 'DONE' arrives. timeout=None waits forever."""
    deadline = None if timeout is None else time.monotonic() + timeout
    while True:
        if deadline is not None and time.monotonic() > deadline:
            raise TimeoutError("Timed out waiting for DONE")
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        print(f"  <- {line}")
        if "DONE" in line:
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="/dev/ttyACM0",
                        help="Serial port (default: /dev/ttyACM0)")
    parser.add_argument("--timeout", type=float, default=None,
                        help="Seconds to wait for DONE per command (default: wait forever)")
    args = parser.parse_args()

    try:
        ser = serial.Serial(args.port, BAUD_RATE, timeout=1)
    except serial.SerialException as e:
        sys.exit(f"Could not open {args.port}: {e}")

    with ser:
        # Opening the port resets the UNO; give the bootloader time to finish.
        time.sleep(2)
        ser.reset_input_buffer()

        for rep in range(1, REPETITIONS + 1):
            print(f"=== Run {rep}/{REPETITIONS} ===")
            for cmd in COMMANDS:
                print(f"  -> {cmd}")
                ser.write((cmd + "\n").encode("utf-8"))
                ser.flush()
                wait_for_done(ser, args.timeout)

    print("All commands completed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\nInterrupted.")
    except TimeoutError as e:
        sys.exit(str(e))
