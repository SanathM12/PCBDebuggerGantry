"""Interactive command line for probing KiCad pads with the gantry.

    python3 -m pcbdebugger --port /dev/ttyACM0 --board board.kicad_pcb
    python3 -m pcbdebugger --port /dev/ttyACM0 --live

With --live, selecting a pad in the KiCad PCB editor moves the gantry to it.
Pads can always be typed as REF:PAD (for example R12:2, or FID1 for a
single-pad footprint).
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from .gantry_link import GantryError, GantryLink
from .kicad_board import Pad, PadLibrary, PadNotFound
from .planner import Calibration, Fiducial, PlannerError, ProbePlanner

try:
    import select

    select.select([sys.stdin], [], [], 0)
    _CAN_SELECT = True
except (ImportError, OSError, ValueError):  # Windows consoles cannot select() stdin.
    _CAN_SELECT = False

YES = {"", "y", "yes"}
ABORT = {"q", "quit", "abort", "n", "no"}
LIVE_POLL_S = 0.25

HELP = """\
Commands:
  calibrate [PAD PAD ...]  record fiducials by jogging to them (2 or more)
  goto PAD                 move over a pad, then ask to touch down
  PAD                      same as goto, e.g. R12:2 or FID1
  down / up                lower or raise the probe at the current pad
  home                     home the gantry (probe is raised first)
  status                   machine position, probe and calibration
  pads REF                 list a footprint's pads
  stop                     emergency stop: drivers off, probe up, rehome after
  help, quit
With --live, selecting a pad in KiCad does the same as typing it."""


class Session:
    def __init__(self, link: GantryLink, planner: ProbePlanner, library: PadLibrary | None,
                 live=None, cal_path: Path | None = None):
        self.link = link
        self.planner = planner
        self.library = library
        self.live = live
        self.cal_path = cal_path
        self._next_live_poll = 0.0

    # -- input ---------------------------------------------------------------
    def _notices(self) -> None:
        while not self.link.notices.empty():
            print(f"\n[gantry] {self.link.notices.get_nowait()}")

    def _poll_live(self) -> Pad | None:
        if self.live is None or time.monotonic() < self._next_live_poll:
            return None
        self._next_live_poll = time.monotonic() + LIVE_POLL_S
        try:
            return self.live.poll()
        except Exception as exc:  # Lost the KiCad connection; keep the CLI usable.
            print(f"\n[kicad] {exc}; live selection disabled")
            self.live = None
            return None

    def wait(self, prompt: str, buttons: bool = False, pads: bool = False):
        """Wait for a typed line, a joystick button press, or a KiCad selection.

        Returns ("line", text), ("button", MachineState), ("pad", Pad) or ("eof", None).
        """
        if buttons:
            self.link.clear_buttons()
        self._notices()
        print(prompt, end="", flush=True)
        if not _CAN_SELECT:
            try:
                return "line", input().strip()
            except EOFError:
                return "eof", None
        while True:
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if ready:
                line = sys.stdin.readline()
                return ("line", line.strip()) if line else ("eof", None)
            if buttons and not self.link.buttons.empty():
                print("[joystick button]")
                return "button", self.link.buttons.get_nowait()
            if pads:
                pad = self._poll_live()
                if pad is not None:
                    print(f"[KiCad selected {pad.name}]")
                    return "pad", pad
            self._notices()

    def lookup(self, spec: str) -> Pad:
        if self.library is None:
            raise PadNotFound("no board loaded; pass --board FILE or --live")
        return self.library.lookup(spec)

    # -- commands ------------------------------------------------------------
    def run(self) -> None:
        print(HELP if self.planner.calibration is None else "Type 'help' for commands.")
        while True:
            try:
                kind, value = self.wait("pcb> ", pads=True)
            except KeyboardInterrupt:  # Ctrl+C at the prompt quits; mid-command it stops.
                print()
                return
            try:
                if kind == "eof":
                    print()
                    return
                if kind == "pad":
                    self.probe_pad(value)
                    continue
                if not value:
                    continue
                command, *args = value.split()
                if command.lower() in {"quit", "exit"}:
                    return
                self.dispatch(command.lower(), args, value)
            except KeyboardInterrupt:
                self.link.stop()
                print("\nStopped. Drivers are off and the probe is up; run 'home'.")
            except (PlannerError, GantryError, PadNotFound, ValueError) as exc:
                print(f"error: {exc}")

    def dispatch(self, command: str, args: list[str], line: str) -> None:
        if command in {"help", "?"}:
            print(HELP)
        elif command == "status":
            self.status()
        elif command == "home":
            if self.link.state().probe_down:
                self.link.probe_up()
            print("Homing...")
            self.link.home()
            print("Homed.")
        elif command == "calibrate":
            self.calibrate(args)
        elif command == "goto" and len(args) == 1:
            self.probe_pad(self.lookup(args[0]))
        elif command == "down":
            self.planner.touchdown()
            print("Probe down.")
        elif command == "up":
            self.planner.lift()
            print("Probe up.")
        elif command == "pads" and len(args) == 1:
            pads = self.library.footprint(args[0]) if self.library else []
            print("\n".join(f"  {p}" for p in pads) or f"no footprint {args[0]}")
        elif command == "stop":
            self.link.stop()
            print("Stopped. Drivers are off and the probe is up; run 'home'.")
        elif len(args) == 0:
            self.probe_pad(self.lookup(line))
        else:
            print(f"unknown command {command!r}; type 'help'")

    def status(self) -> None:
        state = self.link.state()
        print(f"Machine X={state.x:.3f} Y={state.y:.3f} probe={'down' if state.probe_down else 'up'} "
              f"homed={'yes' if state.homed else 'no'}")
        if self.planner.current_pad:
            print(f"Over pad {self.planner.current_pad.name}")
        cal = self.planner.calibration
        if cal is None:
            print("Not calibrated.")
        else:
            t = cal.transform
            print(f"Calibrated {cal.created} with {', '.join(f.pad.name for f in cal.fiducials)}: "
                  f"rotation {t.rotation_deg:.3f} deg, offset ({t.offset_x:.3f}, {t.offset_y:.3f}) mm, "
                  f"mirror_y={t.mirror_y}")

    def probe_pad(self, pad: Pad) -> None:
        """Lift, move over the pad, ask for touchdown, lower the probe."""
        while pad is not None:
            if self.planner.calibration is None:
                print(f"{pad.name}: not calibrated yet; run 'calibrate' first")
                return
            print(f"Moving to {pad} ...")
            x, y = self.planner.move_to_pad(pad)
            print(f"Over {pad.name} at machine X={x:.3f} Y={y:.3f}")
            kind, value = self.wait(
                f"Touch down on {pad.name}? [Enter or joystick button = yes, n = no] ",
                buttons=True, pads=True)
            if kind == "pad":
                pad = value  # A new KiCad selection replaces this pad.
                continue
            if kind == "button" or (kind == "line" and value.lower() in YES):
                self.planner.touchdown()
                print(f"Probe down on {pad.name}.")
                return
            if kind == "line" and value.lower() not in ABORT:
                try:
                    pad = self.lookup(value)
                    continue
                except PadNotFound as exc:
                    print(f"error: {exc}")
            print("Touchdown skipped; probe is up.")
            return

    def calibrate(self, specs: list[str]) -> None:
        state = self.link.state()
        if not state.homed:
            kind, value = self.wait("The gantry is not homed. Home it now? [Y/n] ")
            if kind != "line" or value.lower() not in YES:
                print("Calibration needs a homed gantry.")
                return
            if state.probe_down:
                self.link.probe_up()
            print("Homing...")
            self.link.home()
        elif state.probe_down:
            self.link.probe_up()

        pads = [self.lookup(spec) for spec in specs]
        if specs and len(pads) < 2:
            raise PlannerError("give at least two fiducials")
        how = "select it in KiCad or type REF[:PAD]" if self.live else "type REF[:PAD]"
        fiducials: list[Fiducial] = []
        while True:
            number = len(fiducials) + 1
            if specs:
                if not pads:
                    break
                pad = pads.pop(0)
            else:
                optional = number > 2
                suffix = ", or press Enter to finish" if optional else ""
                kind, value = self.wait(f"Fiducial {number}: {how}{suffix}: ", pads=True)
                if kind == "eof" or (kind == "line" and value.lower() in ABORT):
                    print("Calibration aborted.")
                    return
                if kind == "line" and not value:
                    if optional:
                        break
                    continue
                if kind == "pad":
                    pad = value
                else:
                    try:
                        pad = self.lookup(value)
                    except PadNotFound as exc:
                        print(f"error: {exc}")
                        continue
            kind, value = self.wait(
                f"Jog the probe tip over {pad.name}, then press the joystick button "
                "(or Enter; q aborts): ", buttons=True)
            if kind == "eof" or (kind == "line" and value.lower() in ABORT):
                print("Calibration aborted.")
                return
            here = value if kind == "button" else self.link.state()
            machine = (here.x, here.y)
            fiducials.append(Fiducial(pad, machine))
            print(f"  {pad.name}: board ({pad.x:.3f}, {pad.y:.3f}) -> machine "
                  f"({machine[0]:.3f}, {machine[1]:.3f})")

        cal = self.planner.calibrate(fiducials)
        t, fit = cal.transform, cal.fit
        print(f"Calibrated: rotation {t.rotation_deg:.3f} deg, offset ({t.offset_x:.3f}, "
              f"{t.offset_y:.3f}) mm, mirror_y={t.mirror_y}"
              f"{' (detected)' if fit.mirror_detected else ''}")
        print(f"Fiducial errors: {', '.join(f'{r:.3f}' for r in fit.residuals)} mm; "
              f"spacing ratio {fit.natural_scale:.4f}")
        for note in cal.warnings():
            print(f"warning: {note}")
        if self.cal_path:
            cal.save(self.cal_path)
            print(f"Saved to {self.cal_path}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="pcbdebugger", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="gantry serial port, e.g. /dev/ttyACM0")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--board", type=Path, help="read pads from this .kicad_pcb file")
    source.add_argument("--live", action="store_true",
                        help="follow the pad selected in the running KiCad PCB editor")
    parser.add_argument("--cal", type=Path, default=Path("gantry_calibration.json"),
                        help="calibration file to load and save (default: %(default)s)")
    parser.add_argument("--fresh", action="store_true", help="ignore a saved calibration")
    parser.add_argument("--side", choices=("top", "bottom"), default="top",
                        help="board side facing the probe (default: top)")
    parser.add_argument("--feed", type=float, default=1500.0,
                        help="travel feed in mm/min, 60-1500 (default: %(default)s)")
    parser.add_argument("--travel", type=float, nargs=2, default=(100.0, 100.0),
                        metavar=("X", "Y"), help="travel in mm; match gantry_config.h")
    parser.add_argument("-v", "--verbose", action="store_true", help="print serial traffic")
    args = parser.parse_args(argv)

    live = None
    try:
        if args.live:
            from .kicad_live import KiCadUnavailable, LiveBoard
            try:
                live = LiveBoard()
                library = live.library()
            except KiCadUnavailable as exc:
                print(f"error: {exc}", file=sys.stderr)
                return 1
        else:
            library = PadLibrary.from_file(args.board)
        print(f"Board: {len(library.pads)} pads")

        log = (lambda text: print(f"  {text}")) if args.verbose else None
        link = GantryLink(args.port, log=log)
    except (OSError, ValueError, GantryError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        if isinstance(exc, GantryError):
            print("Is the G-code firmware flashed? Run 'make flash PORT=...'", file=sys.stderr)
        return 1

    with link:
        # Looking down on the bed, a face-up board needs KiCad's Y flipped.
        # Probing the bottom side flips the board, which cancels that.
        planner = ProbePlanner(link, tuple(args.travel), args.feed,
                               mirror_y=args.side == "top")
        if args.cal.exists() and not args.fresh:
            planner.calibration = Calibration.load(args.cal)
            print(f"Loaded calibration from {args.cal} ({planner.calibration.created}). "
                  "Run 'calibrate' if the board has moved.")
        state = link.state()
        print(f"Gantry connected: X={state.x:.3f} Y={state.y:.3f} "
              f"homed={'yes' if state.homed else 'no'}")
        try:
            Session(link, planner, library, live, args.cal).run()
        finally:
            try:
                link.probe_up()  # Never leave the probe resting on the board.
            except (GantryError, OSError):
                pass
    return 0
