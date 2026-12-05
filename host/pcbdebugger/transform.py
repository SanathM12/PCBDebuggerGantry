"""Map KiCad board coordinates to gantry machine coordinates.

The board sits on the gantry bed at an unknown offset and rotation. Jogging
the probe over two or more fiducial pads gives matching (board, machine)
point pairs. A least-squares rigid fit (rotation + translation) of those
pairs maps every other pad onto the machine.

Mirroring: KiCad's Y axis points down the screen. Looking down on a
right-handed gantry, Y points away from you, so a board lying face-up needs
its Y flipped. Two fiducials cannot tell a mirrored fit from an unmirrored
one, so the default comes from configuration. Three or more fiducials pick
whichever fit has the smaller residual.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

Point = tuple[float, float]


@dataclass(frozen=True)
class BoardTransform:
    rotation_deg: float
    offset_x: float
    offset_y: float
    mirror_y: bool
    scale: float = 1.0

    def to_machine(self, x: float, y: float) -> Point:
        if self.mirror_y:
            y = -y
        a = math.radians(self.rotation_deg)
        c, s = math.cos(a) * self.scale, math.sin(a) * self.scale
        return (c * x - s * y + self.offset_x, s * x + c * y + self.offset_y)

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> "BoardTransform":
        return cls(**data)


@dataclass(frozen=True)
class FitResult:
    transform: BoardTransform
    residuals: list[float]   # mm, per fiducial
    natural_scale: float     # machine distance / board distance; ~1.0 expected
    mirror_detected: bool    # True when 3+ points chose the mirror state

    @property
    def max_residual(self) -> float:
        return max(self.residuals)


def _fit(board: list[Point], machine: list[Point], mirror_y: bool, fit_scale: bool) -> FitResult:
    pts = [(x, -y if mirror_y else y) for x, y in board]
    n = len(pts)
    bcx = sum(p[0] for p in pts) / n
    bcy = sum(p[1] for p in pts) / n
    mcx = sum(p[0] for p in machine) / n
    mcy = sum(p[1] for p in machine) / n
    dot = cross = norm = 0.0
    for (bx, by), (mx, my) in zip(pts, machine):
        bx, by, mx, my = bx - bcx, by - bcy, mx - mcx, my - mcy
        dot += bx * mx + by * my
        cross += bx * my - by * mx
        norm += bx * bx + by * by
    if norm == 0:
        raise ValueError("fiducials must be at different board positions")
    angle = math.atan2(cross, dot)
    natural = math.hypot(dot, cross) / norm
    scale = natural if fit_scale else 1.0
    c, s = math.cos(angle) * scale, math.sin(angle) * scale
    transform = BoardTransform(
        rotation_deg=math.degrees(angle),
        offset_x=mcx - (c * bcx - s * bcy),
        offset_y=mcy - (s * bcx + c * bcy),
        mirror_y=mirror_y,
        scale=scale,
    )
    residuals = [
        math.dist(transform.to_machine(*b), m) for b, m in zip(board, machine)
    ]
    return FitResult(transform, residuals, natural, False)


def fit_transform(board: list[Point], machine: list[Point], mirror_y: bool = True,
                  fit_scale: bool = False) -> FitResult:
    """Fit board->machine. With 3+ points the mirror state is detected."""
    if len(board) != len(machine) or len(board) < 2:
        raise ValueError("need at least two fiducial pairs")
    if len(board) < 3:
        return _fit(board, machine, mirror_y, fit_scale)
    fits = [_fit(board, machine, m, fit_scale) for m in (mirror_y, not mirror_y)]
    best = min(fits, key=lambda f: sum(r * r for r in f.residuals))
    return FitResult(best.transform, best.residuals, best.natural_scale, True)
