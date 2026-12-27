"""Unit tests for rvizcam.publish (point, goal, initialpose, marker, CLI, MCP)."""

from __future__ import annotations

import json
import math
from pathlib import Path
from unittest.mock import patch

import pytest

from rvizcam.cli import main as cli_main
from rvizcam.mcp_server import handle_request
from rvizcam.publish import (
    build_goal_msg,
    build_initial_pose_msg,
    build_marker_msg,
    build_point_msg,
    parse_color,
    publish_point,
    yaw_deg_to_quat,
)


def test_color_and_yaw_helpers():
    assert parse_color("red") == (0.95, 0.20, 0.20)
    assert parse_color("0.2, 0.4, 0.6") == pytest.approx((0.2, 0.4, 0.6))
    with pytest.raises(ValueError):
        parse_color("not_a_color")

    qz, qw = yaw_deg_to_quat(90.0)
    assert qz == pytest.approx(math.sin(math.pi / 4.0))
    assert qw == pytest.approx(math.cos(math.pi / 4.0))


def test_message_builders():
    pt = build_point_msg(1.5, -2.0, 0.25, "map")
    assert pt["header"]["frame_id"] == "map"
    assert pt["point"] == {"x": 1.5, "y": -2.0, "z": 0.25}

    goal = build_goal_msg(3.0, 4.0, 0.0, 180.0, "map")
    assert goal["pose"]["orientation"]["z"] == pytest.approx(1.0, abs=1e-5)
    assert goal["pose"]["orientation"]["w"] == pytest.approx(0.0, abs=1e-5)

    init = build_initial_pose_msg(0.5, -0.5, 0.0, "map")
    assert len(init["pose"]["covariance"]) == 36
    assert init["pose"]["covariance"][0] == 0.25

    mk = build_marker_msg(1.0, 2.0, 0.0, "map", color="cyan", label="WP1")
    assert mk["type"] == 9  # TEXT_VIEW_FACING
    assert mk["text"] == "WP1"

    clr = build_marker_msg(0.0, 0.0, 0.0, "map", clear=True)
    assert clr["action"] == 3  # DELETEALL


def test_publish_point_with_marker_and_label():
    calls = []

    def fake_pub(topic, msg_type, payload, **kwargs):
        calls.append((topic, msg_type, payload))
        return ["ros2", "topic", "pub", "--once", topic, msg_type]

    with patch("rvizcam.publish.ros2_topic_pub", side_effect=fake_pub):
        res = publish_point(2.0, 3.0, 0.5, frame="map", show_marker=True, label="A1", color="green")

    assert res["topic"] == "/clicked_point"
    assert res["marker_topic"] == "/rvizcam/markers"
    assert len(calls) == 3  # PointStamped + sphere Marker + text Marker
    assert calls[0][1] == "geometry_msgs/msg/PointStamped"
    assert calls[1][1] == "visualization_msgs/msg/Marker"
    assert calls[2][2]["text"] == "A1"


def test_cli_point_goal_pose_marker_and_mcp(tmp_path: Path, monkeypatch, capsys):
    monkeypatch.setenv("RVIZCAM_CACHE_DIR", str(tmp_path / "cache"))
    published = []

    def fake_pub(topic, msg_type, payload, **kwargs):
        published.append((topic, msg_type, payload))
        return []

    with patch("rvizcam.publish.ros2_topic_pub", side_effect=fake_pub):
        assert cli_main(["point", "1.0", "2.0", "0.5", "--frame", "map", "--show"]) == 0
        out1 = json.loads(capsys.readouterr().out)
        assert out1["point"] == [1.0, 2.0, 0.5]

        assert cli_main(["goal", "4.0", "-1.0", "--yaw", "90", "--frame", "map"]) == 0
        out2 = json.loads(capsys.readouterr().out)
        assert out2["topic"] == "/goal_pose"

        assert cli_main(["pose", "0.0", "0.0", "--yaw", "45", "--frame", "map"]) == 0
        out3 = json.loads(capsys.readouterr().out)
        assert out3["topic"] == "/initialpose"

        assert cli_main(["marker", "--clear", "--frame", "map"]) == 0
        out4 = json.loads(capsys.readouterr().out)
        assert out4["action"] == "DELETEALL"

        # MCP tools
        listed = handle_request({"jsonrpc": "2.0", "id": 1, "method": "tools/list", "params": {}})
        assert listed is not None
        names = {t["name"] for t in listed["result"]["tools"]}
        assert {"rvizcam_point", "rvizcam_goal", "rvizcam_pose", "rvizcam_marker"} <= names

        called = handle_request(
            {
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/call",
                "params": {
                    "name": "rvizcam_point",
                    "arguments": {"x": 2.5, "y": -1.5, "frame": "map", "show": True},
                },
            }
        )
        assert called is not None and called["result"]["isError"] is False
