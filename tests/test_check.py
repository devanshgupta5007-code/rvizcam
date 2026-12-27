"""Unit tests for rvizcam.check (static and live ROS 2 auditing)."""

from __future__ import annotations

import json
from pathlib import Path
from unittest.mock import patch

from rvizcam.check import audit_rviz, parse_topic_qos_reliability
from rvizcam.check import main as check_main

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_static_clean_and_buggy_examples(capsys):
    clean = audit_rviz(REPO_ROOT / "examples" / "demo.rviz")
    assert clean.issue_count == 0
    assert check_main([str(REPO_ROOT / "examples" / "demo.rviz")]) == 0

    buggy = audit_rviz(REPO_ROOT / "examples" / "buggy.rviz")
    kinds = {i.kind for i in buggy.issues}
    assert "MISSING_FIXED_FRAME" in kinds
    assert "ROS1_PLUGIN" in kinds
    assert "MISSING_TOPIC" in kinds
    assert "INVALID_TOPIC" in kinds
    assert "DUPLICATE_DISPLAY" in kinds

    rc = check_main([str(REPO_ROOT / "examples" / "buggy.rviz"), "--json"])
    assert rc == 1
    capsys.readouterr()  # flush


def test_parse_topic_qos_reliability():
    info = """
Type: sensor_msgs/msg/LaserScan
Publisher count: 1

Node name: lidar_driver
Endpoint type: PUBLISHER
QoS profile:
  Reliability: BEST_EFFORT
  Durability: VOLATILE
"""
    assert parse_topic_qos_reliability(info) == ["BEST_EFFORT"]


def test_live_check_detects_inactive_topic_and_qos_mismatch(tmp_path: Path):
    rviz = tmp_path / "live.rviz"
    rviz.write_text(
        """
Visualization Manager:
  Displays:
    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: Scan
      Topic:
        Reliability Policy: Reliable
        Value: /scan
    - Class: rviz_default_plugins/Map
      Enabled: true
      Name: MissingMap
      Topic:
        Reliability Policy: Reliable
        Value: /map
  Global Options:
    Fixed Frame: map
""",
        encoding="utf-8",
    )

    def fake_ros2(launcher, *args, timeout=6.0):
        if args == ("topic", "list"):
            return "/scan\n/tf\n"
        if args == ("topic", "info", "-v", "/scan"):
            return "Endpoint type: PUBLISHER\n  Reliability: BEST_EFFORT\n"
        if args[:2] == ("topic", "echo"):
            return "frame_id: odom\nchild_frame_id: base_link\n"
        return ""

    with patch("rvizcam.check._run_ros2_cmd", side_effect=fake_ros2):
        report = audit_rviz(rviz, live=True)

    kinds = {i.kind for i in report.issues}
    assert "INACTIVE_TOPIC" in kinds
    assert "QOS_MISMATCH" in kinds
    assert "MISSING_TF_FRAME" in kinds
    assert json.loads(json.dumps(report.to_dict()))["live_checked"] is True
