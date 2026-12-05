"""Serial link to the gantry firmware's G-code interface.

One command is in flight at a time. Motion commands (G0, G28, M401, M402)
answer "ok" only after the motion finishes, so `command()` returning means the
machine has arrived. A background thread reads every line, so joystick
BUTTON reports and other unsolicited lines are never lost while a command
waits.
"""

from __future__ import annotations

import queue
import re
import threading
import time
from dataclasses import dataclass

import serial

BAUD_RATE = 115200
FIRMWARE_BANNER = "READY GANTRY 2"
_POSITION = re.compile(
    r"X=(?P<x>-?[\d.]+) Y=(?P<y>-?[\d.]+)(?: PROBE=(?P<probe>\w+))?(?: HOMED=(?P<homed>\d))?"
)


class GantryError(RuntimeError):
    """The firmware rejected or aborted a command."""

    def __init__(self, command: str, reason: str):
        super().__init__(f"{command}: {reason}")
        self.command = command
        self.reason = reason


@dataclass(frozen=True)
class MachineState:
    x: float
    y: float
    probe_down: bool
    homed: bool


def parse_state(line: str) -> MachineState:
    match = _POSITION.search(line)
    if not match:
        raise ValueError(f"no position in {line!r}")
    return MachineState(
        x=float(match["x"]),
        y=float(match["y"]),
        probe_down=match["probe"] == "down",
        homed=match["homed"] == "1",
    )


class GantryLink:
    def __init__(self, port: str, baud: int = BAUD_RATE, boot_wait: float = 2.5,
                 log=None):
        self._serial = serial.Serial(port, baud, timeout=0.1)
        self._log = log or (lambda text: None)
        self._replies: queue.Queue[str] = queue.Queue()
        self.buttons: queue.Queue[MachineState] = queue.Queue()
        self.notices: queue.Queue[str] = queue.Queue()
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._banner = threading.Event()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        # Opening the port resets an Uno; its bootloader runs for about 1.5 s.
        self._banner.wait(boot_wait)
        self.state()  # Confirms the firmware speaks this protocol.

    # -- lifecycle -----------------------------------------------------------
    def close(self) -> None:
        self._closed.set()
        self._reader.join(timeout=1)
        self._serial.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # -- reader --------------------------------------------------------------
    def _read_loop(self) -> None:
        pending = b""
        while not self._closed.is_set():
            try:
                chunk = self._serial.read(256)
            except (serial.SerialException, OSError, TypeError):
                if self._closed.is_set():
                    return
                self.notices.put("ERR serial port lost")
                return
            if not chunk:
                continue
            pending += chunk
            *lines, pending = re.split(rb"\r?\n|\r", pending)
            for raw in lines:
                line = raw.decode("ascii", errors="replace").strip()
                if line:
                    self._dispatch(line)

    def _dispatch(self, line: str) -> None:
        self._log(f"<- {line}")
        if line.startswith("BUTTON"):
            self.buttons.put(parse_state(line))
        elif line == "ok" or line.startswith(("error:", "POS ")):
            self._replies.put(line)
        else:
            if line.startswith("READY"):
                self._banner.set()
            self.notices.put(line)

    # -- commands ------------------------------------------------------------
    def command(self, line: str, timeout: float = 120.0) -> list[str]:
        """Send one G-code line and return its output lines, raising on error."""
        with self._lock:
            while not self._replies.empty():
                self._replies.get_nowait()
            self._log(f"-> {line}")
            self._serial.write((line + "\n").encode("ascii"))
            self._serial.flush()
            output = []
            deadline = time.monotonic() + timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise GantryError(line, "timeout waiting for ok")
                try:
                    reply = self._replies.get(timeout=min(remaining, 0.5))
                except queue.Empty:
                    continue
                if reply == "ok":
                    return output
                if reply.startswith("error:"):
                    raise GantryError(line, reply[len("error:"):])
                output.append(reply)

    def state(self) -> MachineState:
        for line in self.command("M114", timeout=3.0):
            if line.startswith("POS "):
                return parse_state(line)
        raise GantryError("M114", "no position report; is the G-code firmware flashed?")

    def home(self) -> None:
        self.command("G28", timeout=60.0)

    def move_to(self, x: float, y: float, feed_mm_min: float) -> None:
        self.command(f"G0 X{x:.3f} Y{y:.3f} F{feed_mm_min:.0f}")

    def probe_down(self) -> None:
        self.command("M401", timeout=10.0)

    def probe_up(self) -> None:
        self.command("M402", timeout=10.0)

    def stop(self) -> None:
        """Emergency stop: drivers off, probe up, machine must be rehomed."""
        self._serial.write(b"M112\n")
        self._serial.flush()
        time.sleep(0.3)  # Let the aborted command's error and the ok arrive.
        while not self._replies.empty():
            self._replies.get_nowait()

    def clear_buttons(self) -> None:
        while not self.buttons.empty():
            self.buttons.get_nowait()

    def send_raw(self, line: str) -> None:
        """Write a line without waiting for a reply (simulator '!' controls)."""
        self._serial.write((line + "\n").encode("ascii"))
        self._serial.flush()
