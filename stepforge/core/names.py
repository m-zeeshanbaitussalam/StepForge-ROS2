"""Names that are safe in URDF, TF, file systems and ROS packages."""
from __future__ import annotations

import re
import unicodedata


def ascii_text(text: str) -> str:
    text = text.replace("ß", "ss").replace("ø", "o").replace("Ø", "O").replace("æ", "ae").replace("œ", "oe")
    return unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode()


def link_name(text: str, fallback: str = "link") -> str:
    out = re.sub(r"[^A-Za-z0-9_]+", "_", ascii_text(text)).strip("_")
    out = re.sub(r"_+", "_", out)
    if not out:
        return fallback
    return out if not out[0].isdigit() else f"{fallback}_{out}"


def package_name(text: str) -> str:
    """REP 144: lower case, starts with a letter, no doubled or trailing underscore."""
    out = re.sub(r"_+", "_", re.sub(r"[^a-z0-9_]+", "_", ascii_text(text).lower())).strip("_")
    if not out or not out[0].isalpha():
        out = f"robot_{out}".rstrip("_")
    return out if len(out) > 1 else "robot_description"


def unique(name: str, taken: set[str]) -> str:
    candidate, index = name, 2
    while candidate in taken:
        candidate, index = f"{name}_{index}", index + 1
    taken.add(candidate)
    return candidate
