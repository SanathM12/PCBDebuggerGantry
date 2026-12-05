"""Pad positions from a .kicad_pcb file, without KiCad running.

Coordinates are KiCad board coordinates in millimeters: X right, Y down,
as seen from the top of the board.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path

_TOKEN = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()"]+')


@dataclass(frozen=True)
class Pad:
    ref: str
    number: str
    x: float  # mm, KiCad board coordinates
    y: float
    side: str = "top"

    @property
    def name(self) -> str:
        return f"{self.ref}:{self.number}" if self.number else self.ref

    def __str__(self) -> str:
        return f"{self.name} ({self.x:.3f}, {self.y:.3f}) mm"


class PadNotFound(LookupError):
    pass


def parse_sexpr(text: str) -> list:
    """Parse KiCad's s-expression format into nested lists of strings."""
    stack: list[list] = [[]]
    for token in _TOKEN.findall(text):
        if token == "(":
            stack.append([])
        elif token == ")":
            node = stack.pop()
            stack[-1].append(node)
        elif token.startswith('"'):
            stack[-1].append(re.sub(r"\\(.)", r"\1", token[1:-1]))
        else:
            stack[-1].append(token)
    if len(stack) != 1 or not stack[0]:
        raise ValueError("unbalanced s-expression")
    return stack[0][0]


def _child(node: list, head: str) -> list | None:
    for item in node[1:]:
        if isinstance(item, list) and item and item[0] == head:
            return item
    return None


def _children(node: list, head: str):
    return (item for item in node[1:] if isinstance(item, list) and item and item[0] == head)


def _at(node: list) -> tuple[float, float, float]:
    at = _child(node, "at")
    if at is None:
        return 0.0, 0.0, 0.0
    values = [float(v) for v in at[1:4] if not isinstance(v, list) and v != "unlocked"]
    while len(values) < 3:
        values.append(0.0)
    return values[0], values[1], values[2]


def _reference(footprint: list) -> str:
    for prop in _children(footprint, "property"):  # KiCad 8 and later
        if len(prop) > 2 and prop[1] == "Reference":
            return prop[2]
    for text in _children(footprint, "fp_text"):  # KiCad 6 and 7
        if len(text) > 2 and text[1] == "reference":
            return text[2]
    return "?"


def footprint_pads(footprint: list) -> list[Pad]:
    fx, fy, rotation = _at(footprint)
    layer = _child(footprint, "layer")
    side = "bottom" if layer is not None and layer[1].startswith("B.") else "top"
    ref = _reference(footprint)
    # Pad (at) is in the footprint frame. KiCad rotates counterclockwise as
    # seen on screen, which is clockwise in its Y-down math frame.
    c, s = math.cos(math.radians(rotation)), math.sin(math.radians(rotation))
    pads = []
    for pad in _children(footprint, "pad"):
        px, py, _ = _at(pad)
        number = pad[1] if len(pad) > 1 and isinstance(pad[1], str) else ""
        pads.append(Pad(ref, number, fx + px * c + py * s, fy - px * s + py * c, side))
    return pads


def load_pads(path: str | Path) -> list[Pad]:
    tree = parse_sexpr(Path(path).read_text(encoding="utf-8"))
    if not tree or tree[0] != "kicad_pcb":
        raise ValueError(f"{path} is not a .kicad_pcb file")
    pads: list[Pad] = []
    for head in ("footprint", "module"):  # "module" in KiCad 5 files
        for footprint in _children(tree, head):
            pads.extend(footprint_pads(footprint))
    return pads


class PadLibrary:
    """Look up pads by "REF:NUMBER", or "REF" for a footprint with one pad."""

    def __init__(self, pads: list[Pad]):
        self.pads = pads
        self._by_ref: dict[str, list[Pad]] = {}
        for pad in pads:
            self._by_ref.setdefault(pad.ref.upper(), []).append(pad)

    @classmethod
    def from_file(cls, path: str | Path) -> "PadLibrary":
        return cls(load_pads(path))

    def footprint(self, ref: str) -> list[Pad]:
        return self._by_ref.get(ref.upper(), [])

    def lookup(self, spec: str) -> Pad:
        ref, _, number = spec.strip().partition(":")
        pads = self.footprint(ref)
        if not pads:
            raise PadNotFound(f"no footprint {ref!r} on the board")
        if not number:
            distinct = {p.number for p in pads}
            if len(distinct) == 1:
                return pads[0]
            numbers = ", ".join(sorted(distinct, key=_natural))
            raise PadNotFound(f"{ref} has several pads; use {ref}:<pad> with one of {numbers}")
        matches = [p for p in pads if p.number.upper() == number.upper()]
        if not matches:
            numbers = ", ".join(sorted({p.number for p in pads}, key=_natural))
            raise PadNotFound(f"{ref} has no pad {number!r}; pads are {numbers}")
        return matches[0]


def _natural(text: str):
    return [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", text)]
