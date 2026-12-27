"""RViz2 .rviz YAML parsing, display extraction, and camera view patching."""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml


@dataclass
class RvizDisplay:
    name: str
    class_name: str
    enabled: bool
    topic: str | None
    reliability: str | None
    durability: str | None
    raw: dict[str, Any]


def load_rviz_yaml(path: str | Path) -> dict[str, Any]:
    """Load an RViz2 .rviz YAML file into a dictionary."""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"rvizcam: .rviz file not found: {p}")
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise TypeError(f"rvizcam: invalid .rviz YAML root in {p}")
    return data


def save_rviz_yaml(data: dict[str, Any], path: str | Path) -> Path:
    dest = Path(path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return dest


def get_fixed_frame(data: dict[str, Any]) -> str:
    vm = data.get("Visualization Manager") or {}
    go = vm.get("Global Options") or {}
    return str(go.get("Fixed Frame") or "").strip()


def _extract_topic_and_qos(item: dict[str, Any]) -> tuple[str | None, str | None, str | None]:
    """Extract topic value and QoS reliability/durability from an RViz2 display dict."""
    for key in ("Topic", "Description Topic", "Marker Topic"):
        val = item.get(key)
        if isinstance(val, dict):
            t = val.get("Value")
            rel = val.get("Reliability Policy")
            dur = val.get("Durability Policy")
            return (
                str(t).strip() if t is not None else "",
                str(rel).strip() if rel is not None else None,
                str(dur).strip() if dur is not None else None,
            )
        if isinstance(val, str):
            return val.strip(), None, None
    return None, None, None


def extract_displays(data: dict[str, Any]) -> list[RvizDisplay]:
    """Recursively extract all displays (including inside Display Groups) from a .rviz dict."""
    vm = data.get("Visualization Manager") or {}
    raw_displays = vm.get("Displays") or []
    out: list[RvizDisplay] = []

    def _walk(items: list[Any]) -> None:
        for item in items:
            if not isinstance(item, dict):
                continue
            cls = str(item.get("Class") or "").strip()
            name = str(item.get("Name") or "").strip()
            enabled = bool(item.get("Enabled", True))
            if cls.endswith("/Group") and isinstance(item.get("Displays"), list):
                _walk(item["Displays"])
                continue
            topic, rel, dur = _extract_topic_and_qos(item)
            out.append(
                RvizDisplay(
                    name=name,
                    class_name=cls,
                    enabled=enabled,
                    topic=topic,
                    reliability=rel,
                    durability=dur,
                    raw=item,
                )
            )

    if isinstance(raw_displays, list):
        _walk(raw_displays)
    return out


def patch_orbit_view(
    data: dict[str, Any],
    *,
    focal_point: tuple[float, float, float] = (0.0, 0.0, 0.0),
    distance: float = 8.0,
    yaw_deg: float = 45.0,
    pitch_deg: float = 35.0,
    target_frame: str = "<Fixed Frame>",
) -> dict[str, Any]:
    """Return a deep copy of .rviz YAML with Current View set to an Orbit camera."""
    patched = copy.deepcopy(data)
    vm = patched.setdefault("Visualization Manager", {})
    views = vm.setdefault("Views", {})
    views["Current"] = {
        "Class": "rviz_default_plugins/Orbit",
        "Distance": float(distance),
        "Enable Stereo Rendering": {"Value": False},
        "Focal Point": {
            "X": float(focal_point[0]),
            "Y": float(focal_point[1]),
            "Z": float(focal_point[2]),
        },
        "Focal Shape Fixed Size": True,
        "Focal Shape Size": 0.05,
        "Invert Z Axis": False,
        "Name": "Current View",
        "Near Clip Distance": 0.01,
        "Pitch": round(math.radians(pitch_deg), 5),
        "Target Frame": target_frame,
        "Value": "Orbit (rviz)",
        "Yaw": round(math.radians(yaw_deg), 5),
    }
    return patched


def patch_top_view(
    data: dict[str, Any],
    *,
    x: float = 0.0,
    y: float = 0.0,
    scale: float = 40.0,
    angle_deg: float = 0.0,
    target_frame: str = "<Fixed Frame>",
) -> dict[str, Any]:
    """Return a deep copy of .rviz YAML with Current View set to TopDownOrtho."""
    patched = copy.deepcopy(data)
    vm = patched.setdefault("Visualization Manager", {})
    views = vm.setdefault("Views", {})
    views["Current"] = {
        "Angle": round(math.radians(angle_deg), 5),
        "Class": "rviz_default_plugins/TopDownOrtho",
        "Enable Stereo Rendering": {"Value": False},
        "Name": "Current View",
        "Near Clip Distance": 0.01,
        "Scale": float(scale),
        "Target Frame": target_frame,
        "Value": "TopDownOrtho (rviz)",
        "X": float(x),
        "Y": float(y),
    }
    return patched


def camera_look_to_orbit(
    cam: tuple[float, float, float],
    tgt: tuple[float, float, float],
) -> tuple[tuple[float, float, float], float, float, float]:
    """Convert (cam, tgt) world points into RViz Orbit (focal_point, distance, yaw_deg, pitch_deg)."""
    dx = cam[0] - tgt[0]
    dy = cam[1] - tgt[1]
    dz = cam[2] - tgt[2]
    dist = math.sqrt(dx * dx + dy * dy + dz * dz) or 0.1
    horiz = math.hypot(dx, dy)
    yaw_deg = math.degrees(math.atan2(dy, dx))
    pitch_deg = math.degrees(math.atan2(dz, horiz))
    return tgt, dist, yaw_deg, pitch_deg
