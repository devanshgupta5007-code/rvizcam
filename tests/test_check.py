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


def test_robot_model_file_tools_and_fix(tmp_path: Path):
    from rvizcam.check import fix_rviz_yaml

    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot name='bot'/>", encoding="utf-8")
    rviz = tmp_path / "cfg.rviz"
    rviz.write_text(
        f"""
Visualization Manager:
  Global Options:
    Fixed Frame: map
  Displays:
    - Class: rviz_default_plugins/RobotModel
      Enabled: true
      Name: ValidBot
      Description Source: File
      Description File: {urdf}
    - Class: rviz_default_plugins/RobotModel
      Enabled: true
      Name: MissingBot
      Description Source: File
      Description File: {tmp_path / "nope.urdf"}
  Tools:
    - Class: rviz/Interact
""",
        encoding="utf-8",
    )
    report = audit_rviz(rviz)
    kinds = [i.kind for i in report.issues]
    assert "MISSING_TOPIC" not in kinds
    assert "MISSING_FILE" in kinds
    assert "ROS1_PLUGIN" in kinds

    out_rviz = tmp_path / "fixed.rviz"
    assert check_main([str(REPO_ROOT / "examples" / "buggy.rviz"), "--fix", "--out", str(out_rviz)]) == 0
    fixed_report = audit_rviz(out_rviz)
    fixed_kinds = {i.kind for i in fixed_report.issues}
    assert "ROS1_PLUGIN" not in fixed_kinds
    assert "INVALID_TOPIC" not in fixed_kinds

    data_fixed, changes = fix_rviz_yaml({"Visualization Manager": {"Tools": [{"Class": "rviz/MoveCamera"}]}})
    assert data_fixed["Visualization Manager"]["Tools"][0]["Class"] == "rviz_default_plugins/MoveCamera"
    assert len(changes) == 1


def test_live_durability_any_pub_and_tf_normalization(tmp_path: Path):
    from rvizcam.check import parse_topic_qos

    rviz = tmp_path / "dur.rviz"
    rviz.write_text(
        """
Visualization Manager:
  Global Options:
    Fixed Frame: /map
  Displays:
    - Class: rviz_default_plugins/Map
      Enabled: true
      Name: Map
      Topic:
        Reliability Policy: System Default
        Durability Policy: Transient Local
        Value: /map
""",
        encoding="utf-8",
    )
    info = """
Endpoint type: PUBLISHER
  Reliability: RELIABLE
  Durability: TRANSIENT_LOCAL
Endpoint type: PUBLISHER
  Reliability: BEST_EFFORT
  Durability: VOLATILE
"""
    assert parse_topic_qos(info) == [
        {"reliability": "RELIABLE", "durability": "TRANSIENT_LOCAL"},
        {"reliability": "BEST_EFFORT", "durability": "VOLATILE"},
    ]
    seen_cmds = []

    def fake_ros2(launcher, *args, timeout=6.0):
        seen_cmds.append(args)
        if args == ("topic", "list"):
            return "/map\n/tf_static\n"
        if args == ("topic", "info", "-v", "/map"):
            return info
        if args[:2] == ("topic", "echo") and "/tf_static" in args:
            return "frame_id: map\nchild_frame_id: odom\n"
        return ""

    with patch("rvizcam.check._run_ros2_cmd", side_effect=fake_ros2):
        report = audit_rviz(rviz, live=True)

    kinds = {i.kind for i in report.issues}
    assert "QOS_MISMATCH" in kinds
    assert "QOS_DURABILITY_MISMATCH" in kinds
    assert "MISSING_TF_FRAME" not in kinds
    assert any("--qos-durability" in c and "transient_local" in c for c in seen_cmds)


def test_check_main_handles_bad_yaml(tmp_path: Path):
    bad = tmp_path / "bad.rviz"
    bad.write_text(":\n  - [unclosed", encoding="utf-8")
    assert check_main([str(bad)]) == 2
