"""Probe planner: turns a KiCad pad into a safe sequence of gantry commands.

The MCU owns step timing, ramps, homing and the probe interlocks. This layer
owns the board model: the fiducial calibration, the board-to-machine
transform, travel checks, and the lift -> move -> touchdown sequence.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path

from .gantry_link import GantryLink, MachineState
from .kicad_board import Pad
from .transform import BoardTransform, FitResult, fit_transform

# Warn when a fit looks wrong. Positions are quantized to 0.025 mm per step.
MAX_RESIDUAL_MM = 0.3
MAX_SCALE_ERROR = 0.01


class PlannerError(RuntimeError):
    pass


@dataclass
class Fiducial:
    pad: Pad
    machine: tuple[float, float]


@dataclass
class Calibration:
    transform: BoardTransform
    fiducials: list[Fiducial]
    fit: FitResult | None = None
    created: str = field(default_factory=lambda: time.strftime("%Y-%m-%d %H:%M:%S"))

    def warnings(self) -> list[str]:
        if self.fit is None:
            return []
        notes = []
        if self.fit.max_residual > MAX_RESIDUAL_MM:
            notes.append(
                f"largest fiducial error is {self.fit.max_residual:.3f} mm; re-jog the fiducials"
            )
        if abs(self.fit.natural_scale - 1) > MAX_SCALE_ERROR:
            notes.append(
                f"fiducial spacing on the machine is {self.fit.natural_scale:.4f}x the board "
                "spacing; check GANTRY_FULL_STEPS_PER_MM or that the right pads were jogged to"
            )
        if len(self.fiducials) < 3:
            notes.append(
                "two fiducials cannot detect a mirrored board; check the first probe "
                "position, or add a third fiducial"
            )
        return notes

    def save(self, path: str | Path) -> None:
        data = {
            "created": self.created,
            "transform": self.transform.to_dict(),
            "fiducials": [
                {"pad": f.pad.name, "board": [f.pad.x, f.pad.y], "machine": list(f.machine)}
                for f in self.fiducials
            ],
        }
        Path(path).write_text(json.dumps(data, indent=2) + "\n")

    @classmethod
    def load(cls, path: str | Path) -> "Calibration":
        data = json.loads(Path(path).read_text())
        fiducials = []
        for item in data["fiducials"]:
            ref, _, number = item["pad"].partition(":")
            fiducials.append(Fiducial(Pad(ref, number, *item["board"]), tuple(item["machine"])))
        return cls(BoardTransform.from_dict(data["transform"]), fiducials,
                   created=data.get("created", ""))


class ProbePlanner:
    def __init__(self, link: GantryLink, travel_mm: tuple[float, float] = (100.0, 100.0),
                 feed_mm_min: float = 1500.0, mirror_y: bool = True):
        self.link = link
        self.travel = travel_mm
        self.feed = feed_mm_min
        self.mirror_y = mirror_y
        self.calibration: Calibration | None = None
        self.current_pad: Pad | None = None

    # -- calibration ---------------------------------------------------------
    def calibrate(self, fiducials: list[Fiducial]) -> Calibration:
        fit = fit_transform([(f.pad.x, f.pad.y) for f in fiducials],
                            [f.machine for f in fiducials], mirror_y=self.mirror_y)
        self.calibration = Calibration(fit.transform, fiducials, fit)
        return self.calibration

    def machine_target(self, pad: Pad) -> tuple[float, float]:
        if self.calibration is None:
            raise PlannerError("not calibrated; run 'calibrate' first")
        x, y = self.calibration.transform.to_machine(pad.x, pad.y)
        if not (0 <= x <= self.travel[0] and 0 <= y <= self.travel[1]):
            raise PlannerError(
                f"{pad.name} maps to X={x:.2f} Y={y:.2f}, outside the "
                f"{self.travel[0]:g} x {self.travel[1]:g} mm travel"
            )
        return x, y

    # -- motion --------------------------------------------------------------
    def ensure_homed(self) -> MachineState:
        state = self.link.state()
        if not state.homed:
            raise PlannerError("gantry is not homed; run 'home' first")
        return state

    def lift(self) -> None:
        self.link.probe_up()

    def move_to_pad(self, pad: Pad) -> tuple[float, float]:
        """Lift the probe if needed and move over the pad. Does not touch down."""
        x, y = self.machine_target(pad)
        state = self.ensure_homed()
        if state.probe_down:
            self.link.probe_up()
        self.current_pad = None
        self.link.move_to(x, y, self.feed)
        self.current_pad = pad
        return x, y

    def touchdown(self) -> None:
        if self.current_pad is None:
            raise PlannerError("move to a pad before touching down")
        self.link.probe_down()
