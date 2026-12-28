"""Read material densities with their units straight from the STEP text.

Open CASCADE links densities to parts correctly but ignores SI prefixes of the
unit: 7850 kg/m3 arrives as 0.00785 g/cm3. A wrong density would silently
give wrong inertia, so the number and unit are taken from the file itself.
"""
from __future__ import annotations

import math
import mmap
import re
from pathlib import Path

_PREFIX = {b"KILO": 1e3, b"HECTO": 1e2, b"DECA": 1e1, b"DECI": 1e-1, b"CENTI": 1e-2, b"MILLI": 1e-3, b"MICRO": 1e-6}
_ITEM = re.compile(
    rb"MEASURE_REPRESENTATION_ITEM\s*\(\s*'density[^']*'\s*,\s*\w+\s*\(\s*([-+0-9.Ee]+)\s*\)\s*,\s*#(\d+)\s*\)", re.I)
PLAUSIBLE = (5.0, 25000.0)  # kg/m3, from light foam to osmium


class Densities:
    def __init__(self, path: Path):
        self.entries: list[tuple[float, float | None]] = []  # number in the file, kg/m3
        if path.stat().st_size == 0:
            return
        with path.open("rb") as handle, mmap.mmap(handle.fileno(), 0, access=mmap.ACCESS_READ) as data:
            units: dict[bytes, float | None] = {}
            for match in _ITEM.finditer(data):
                value, unit = float(match.group(1)), match.group(2)
                if unit not in units:
                    units[unit] = self._factor(data, unit)
                factor = units[unit]
                entry = (value, value * factor if factor else None)
                if entry not in self.entries:
                    self.entries.append(entry)

    @staticmethod
    def _entity(data, key: bytes) -> bytes:
        match = re.search(rb"#" + key + rb"\s*=\s*([^;]*);", data)
        return match.group(1) if match else b""

    def _factor(self, data, unit: bytes) -> float | None:
        """Multiplier to kg/m3."""
        mass = length = None
        for key in re.findall(rb"#(\d+)", self._entity(data, unit)):
            element = re.search(rb"DERIVED_UNIT_ELEMENT\s*\(\s*#(\d+)\s*,\s*([-+0-9.Ee]+)", self._entity(data, key))
            if not element:
                return None
            base, power = self._entity(data, element.group(1)), float(element.group(2))
            si = re.search(rb"SI_UNIT\s*\(\s*(?:\$|\.(\w+)\.)\s*,\s*\.(GRAM|METRE)\.", base)
            if not si:
                return None  # inch or pound units: do not guess
            scale = _PREFIX.get(si.group(1), None) if si.group(1) else 1.0
            if scale is None:
                return None
            if si.group(2) == b"GRAM":
                mass = (scale * 1e-3, power)
            else:
                length = (scale, power)
        if mass is None or length is None:
            return None
        if mass[1] == 1 and length[1] == -3:
            return mass[0] * length[0] ** -3
        if mass[1] == 3 and length[1] == 2:  # Open CASCADE writes g/cm3 with these wrong exponents
            return mass[0] * length[0] ** -3
        return None

    def resolve(self, from_kernel: float) -> float | None:
        """kg/m3 for the number Open CASCADE returned, or None when it is not certain."""
        if from_kernel <= 0:
            return None
        found = set()
        for value, true in self.entries:
            if value <= 0:
                continue
            shift = math.log10(value / from_kernel)
            if abs(shift - round(shift)) < 1e-6:  # same digits, different power of ten
                found.add(None if true is None else round(true, 6))
        if len(found) != 1:
            return None
        density = found.pop()
        return density if density and PLAUSIBLE[0] <= density <= PLAUSIBLE[1] else None
