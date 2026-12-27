"""Unit tests for rvizcam.rviz_yaml and rvizcam.config."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from rvizcam.config import load_config, resolve_target
from rvizcam.rviz_yaml import (
    camera_look_to_orbit,
    extract_displays,
    get_fixed_frame,
    load_rviz_yaml,
    patch_orbit_view,
    patch_top_view,
)

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_parse_demo_rviz():
    data = load_rviz_yaml(REPO_ROOT / "examples" / "demo.rviz")
    assert get_fixed_frame(data) == "map"
    displays = extract_displays(data)
    assert len(displays) == 4
    by_name = {d.name: d for d in displays}
    assert by_name["LiDAR"].topic == "/scan"
    assert by_name["LiDAR"].reliability == "Best Effort"
    assert by_name["SLAM Map"].topic == "/map"


def test_patch_orbit_and_top_views():
    data = load_rviz_yaml(REPO_ROOT / "examples" / "demo.rviz")
    orb = patch_orbit_view(data, focal_point=(1.0, 2.0, 0.5), distance=6.0, yaw_deg=90.0, pitch_deg=30.0)
    cur = orb["Visualization Manager"]["Views"]["Current"]
    assert cur["Class"] == "rviz_default_plugins/Orbit"
    assert cur["Distance"] == 6.0
    assert cur["Focal Point"] == {"X": 1.0, "Y": 2.0, "Z": 0.5}
    assert cur["Yaw"] == pytest.approx(math.pi / 2.0, abs=1e-4)

    top = patch_top_view(data, x=3.0, y=-4.0, scale=25.0, target_frame="base_link")
    tcur = top["Visualization Manager"]["Views"]["Current"]
    assert tcur["Class"] == "rviz_default_plugins/TopDownOrtho"
    assert tcur["Scale"] == 25.0
    assert tcur["Target Frame"] == "base_link"


def test_camera_look_to_orbit():
    focal, dist, yaw_deg, pitch_deg = camera_look_to_orbit((0.0, 4.0, 3.0), (0.0, 0.0, 0.0))
    assert focal == (0.0, 0.0, 0.0)
    assert dist == pytest.approx(5.0)
    assert yaw_deg == pytest.approx(90.0)
    assert pitch_deg == pytest.approx(math.degrees(math.atan2(3.0, 4.0)))


def test_config_loading_and_env_override(tmp_path: Path, monkeypatch):
    cfg_file = tmp_path / "config.toml"
    cfg_file.write_text(
        """
launcher = "distrobox enter ros2 --"
backend = "scrot"
crop_panels = false

[profiles.slam]
rviz = "/tmp/slam.rviz"
""",
        encoding="utf-8",
    )
    monkeypatch.delenv("RVIZCAM_LAUNCHER", raising=False)
    cfg = load_config(cfg_file)
    assert cfg.launcher == ["distrobox", "enter", "ros2", "--"]
    assert cfg.backend == "scrot"
    assert cfg.crop_panels is False
    path, prof = resolve_target("slam", cfg)
    assert path == "/tmp/slam.rviz"
    assert prof is not None
