"""Read the pad selected in a running KiCad PCB editor through the IPC API.

Requires KiCad 10.0.6 or later with the API server enabled
(Preferences > Plugins > Enable KiCad API) and the kicad-python package
(`pip install kicad-python`). The PCB editor must have the board open.
"""

from __future__ import annotations

from .kicad_board import Pad, PadLibrary

NM_PER_MM = 1_000_000


class KiCadUnavailable(RuntimeError):
    pass


def _kiid(value) -> str:
    return getattr(value, "value", str(value))


class LiveBoard:
    def __init__(self):
        try:
            from kipy import KiCad
            from kipy.board_types import FootprintInstance
            from kipy.board_types import Pad as KiPad
            from kipy.util.board_layer import canonical_name
        except ImportError as exc:
            raise KiCadUnavailable(
                "kicad-python is not installed; run: pip install kicad-python"
            ) from exc
        self._footprint_type = FootprintInstance
        self._pad_type = KiPad
        self._layer_name = canonical_name
        try:
            self._kicad = KiCad(client_name="pcbdebugger")
            self._board = self._kicad.get_board()
        except Exception as exc:  # kipy raises several connection error types
            raise KiCadUnavailable(
                "cannot reach the KiCad PCB editor. Open the board in KiCad and enable "
                "Preferences > Plugins > Enable KiCad API."
            ) from exc
        self._footprints: dict[str, tuple[str, str]] = {}  # id -> (ref, side)
        self._last_selection: tuple[str, ...] = self._selection_key(self._selection())

    # -- board snapshot ------------------------------------------------------
    def library(self) -> PadLibrary:
        """All pads on the board, for typed REF:PAD lookups."""
        pads = []
        for footprint in self._board.get_footprints():
            ref, side = self._describe(footprint)
            for pad in footprint.definition.pads:
                pads.append(self._to_pad(pad, ref, side))
        return PadLibrary(pads)

    def _describe(self, footprint) -> tuple[str, str]:
        ref = footprint.reference_field.text.value
        side = "bottom" if self._layer_name(footprint.layer).startswith("B.") else "top"
        self._footprints[_kiid(footprint.id)] = (ref, side)
        return ref, side

    @staticmethod
    def _to_pad(pad, ref: str, side: str) -> Pad:
        return Pad(ref, pad.number, pad.position.x / NM_PER_MM, pad.position.y / NM_PER_MM, side)

    def _owner(self, pad) -> tuple[str, str]:
        parent = getattr(pad, "parent", None)  # KiCad 10.0.6 and later
        key = _kiid(parent) if parent is not None else None
        if key and key not in self._footprints:
            self.library()  # Footprints were added or renumbered since the last scan.
        return self._footprints.get(key, ("?", "top"))

    # -- selection -----------------------------------------------------------
    def _selection(self):
        return list(self._board.get_selection())

    @staticmethod
    def _selection_key(items) -> tuple[str, ...]:
        return tuple(sorted(_kiid(getattr(item, "id", "")) for item in items))

    def poll(self) -> Pad | None:
        """Return the newly selected pad, once per selection change.

        A selected footprint with a single pad (a fiducial) counts as that pad.
        """
        items = self._selection()
        key = self._selection_key(items)
        if key == self._last_selection:
            return None
        self._last_selection = key
        if len(items) != 1:
            return None
        item = items[0]
        if isinstance(item, self._pad_type):
            return self._to_pad(item, *self._owner(item))
        if isinstance(item, self._footprint_type):
            pads = list(item.definition.pads)
            if len(pads) == 1:
                return self._to_pad(pads[0], *self._describe(item))
        return None
