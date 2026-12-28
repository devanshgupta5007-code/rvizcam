"""Publish points, 2D goals, initial poses, and visual markers into ROS 2 / RViz2."""

from __future__ import annotations

import math
import subprocess
from typing import Any

import yaml

COLOR_MAP: dict[str, tuple[float, float, float]] = {
    "red": (0.95, 0.20, 0.20),
    "green": (0.18, 0.85, 0.30),
    "blue": (0.20, 0.50, 0.98),
    "yellow": (0.98, 0.85, 0.15),
    "cyan": (0.15, 0.88, 0.92),
    "magenta": (0.92, 0.25, 0.85),
    "orange": (0.98, 0.55, 0.12),
    "white": (0.96, 0.96, 0.96),
}


def parse_color(value: str) -> tuple[float, float, float]:
    """Parse a named color or 'r,g,b' float triplet into (r, g, b) in [0, 1]."""
    key = value.strip().lower()
    if key in COLOR_MAP:
        return COLOR_MAP[key]
    parts = [p.strip() for p in key.split(",")]
    if len(parts) == 3:
        rgb = tuple(max(0.0, min(1.0, float(p))) for p in parts)
        return (rgb[0], rgb[1], rgb[2])
    raise ValueError(
        f"rvizcam: invalid color '{value}'. Use one of {', '.join(COLOR_MAP)} or 'r,g,b'."
    )


def yaw_deg_to_quat(yaw_deg: float) -> tuple[float, float]:
    """Convert planar yaw in degrees to quaternion (z, w)."""
    half = math.radians(yaw_deg) * 0.5
    return (math.sin(half), math.cos(half))


def build_point_msg(x: float, y: float, z: float, frame: str) -> dict[str, Any]:
    """Build a geometry_msgs/msg/PointStamped payload."""
    return {
        "header": {"frame_id": frame},
        "point": {"x": float(x), "y": float(y), "z": float(z)},
    }


def build_goal_msg(x: float, y: float, z: float, yaw_deg: float, frame: str) -> dict[str, Any]:
    """Build a geometry_msgs/msg/PoseStamped payload (RViz2 2D Goal Pose)."""
    qz, qw = yaw_deg_to_quat(yaw_deg)
    return {
        "header": {"frame_id": frame},
        "pose": {
            "position": {"x": float(x), "y": float(y), "z": float(z)},
            "orientation": {"x": 0.0, "y": 0.0, "z": round(qz, 6), "w": round(qw, 6)},
        },
    }


def build_initial_pose_msg(
    x: float,
    y: float,
    yaw_deg: float,
    frame: str,
) -> dict[str, Any]:
    """Build a geometry_msgs/msg/PoseWithCovarianceStamped payload (RViz2 2D Pose Estimate)."""
    qz, qw = yaw_deg_to_quat(yaw_deg)
    cov = [0.0] * 36
    cov[0] = 0.25  # x variance
    cov[7] = 0.25  # y variance
    cov[35] = 0.0685  # yaw variance (~15 deg)^2
    return {
        "header": {"frame_id": frame},
        "pose": {
            "pose": {
                "position": {"x": float(x), "y": float(y), "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": round(qz, 6), "w": round(qw, 6)},
            },
            "covariance": cov,
        },
    }


MARKER_TYPES: dict[str, int] = {
    "arrow": 0,
    "sphere": 2,
    "line_strip": 4,
}


def build_marker_msg(
    x: float,
    y: float,
    z: float,
    frame: str,
    *,
    marker_id: int = 0,
    ns: str = "rvizcam",
    scale: float = 0.25,
    color: str = "red",
    label: str | None = None,
    clear: bool = False,
    marker_type: str = "sphere",
    yaw_deg: float = 0.0,
    points: list[tuple[float, float, float]] | None = None,
    delete_id: int | None = None,
) -> dict[str, Any]:
    """Build a visualization_msgs/msg/Marker payload (sphere, arrow, line_strip, text, DELETE, DELETEALL)."""
    if clear:
        return {
            "header": {"frame_id": frame},
            "ns": ns,
            "id": int(marker_id),
            "action": 3,  # DELETEALL
        }
    if delete_id is not None:
        return {
            "header": {"frame_id": frame},
            "ns": ns,
            "id": int(delete_id),
            "action": 2,  # DELETE
        }

    r, g, b = parse_color(color)
    is_text = bool(label)
    if is_text:
        mtype = 9  # TEXT_VIEW_FACING
    else:
        key = marker_type.strip().lower()
        if key not in MARKER_TYPES:
            raise ValueError(
                f"rvizcam: invalid marker_type '{marker_type}'. Choose from: {', '.join(MARKER_TYPES)}."
            )
        mtype = MARKER_TYPES[key]

    qz, qw = yaw_deg_to_quat(yaw_deg)
    if mtype == 0:
        scale_msg = {"x": float(scale) * 2.0, "y": float(scale) * 0.4, "z": float(scale) * 0.4}
    elif mtype == 4:
        scale_msg = {"x": float(scale), "y": 0.0, "z": 0.0}
    else:
        scale_msg = {"x": float(scale), "y": float(scale), "z": float(scale)}

    msg: dict[str, Any] = {
        "header": {"frame_id": frame},
        "ns": ns,
        "id": int(marker_id),
        "type": mtype,
        "action": 0,  # ADD
        "pose": {
            "position": {"x": float(x), "y": float(y), "z": float(z)},
            "orientation": {"x": 0.0, "y": 0.0, "z": round(qz, 6), "w": round(qw, 6)},
        },
        "scale": scale_msg,
        "color": {"r": r, "g": g, "b": b, "a": 0.95},
    }
    if mtype == 4:
        msg["points"] = [{"x": float(px), "y": float(py), "z": float(pz)} for px, py, pz in (points or [])]
    if is_text:
        msg["text"] = str(label)
    return msg


def ros2_topic_pub(
    topic: str,
    msg_type: str,
    payload: dict[str, Any],
    *,
    launcher: list[str] | None = None,
    once: bool = True,
    timeout: float = 10.0,
) -> list[str]:
    """Publish a ROS 2 message via `ros2 topic pub` and return the executed command."""
    yaml_str = yaml.safe_dump(payload, default_flow_style=True, width=4096).strip()
    cmd = [*(launcher or []), "ros2", "topic", "pub"]
    if once:
        cmd.append("--once")
    cmd.extend([topic, msg_type, yaml_str])

    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            check=False,
            timeout=timeout,
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(
            f"rvizcam: `ros2 topic pub` timed out after {timeout}s on '{topic}'"
        ) from exc
    except OSError as exc:
        raise RuntimeError(f"rvizcam: failed to invoke `ros2 topic pub`: {exc}") from exc
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout or "").strip()
        raise RuntimeError(f"rvizcam: `ros2 topic pub` failed ({proc.returncode}): {err}")
    return cmd


def publish_point(
    x: float,
    y: float,
    z: float = 0.0,
    *,
    frame: str = "map",
    topic: str = "/clicked_point",
    launcher: list[str] | None = None,
    show_marker: bool = False,
    marker_topic: str = "/rvizcam/markers",
    marker_id: int = 0,
    color: str = "red",
    scale: float = 0.25,
    label: str | None = None,
) -> dict[str, Any]:
    """Publish a PointStamped on `topic` and optionally drop a visible RViz2 marker."""
    msg = build_point_msg(x, y, z, frame)
    ros2_topic_pub(topic, "geometry_msgs/msg/PointStamped", msg, launcher=launcher)

    result: dict[str, Any] = {
        "topic": topic,
        "type": "geometry_msgs/msg/PointStamped",
        "frame": frame,
        "point": [x, y, z],
    }
    if show_marker or label:
        sphere = build_marker_msg(
            x, y, z, frame, marker_id=marker_id, scale=scale, color=color
        )
        ros2_topic_pub(
            marker_topic, "visualization_msgs/msg/Marker", sphere, launcher=launcher
        )
        if label:
            txt = build_marker_msg(
                x,
                y,
                z + scale * 1.1,
                frame,
                marker_id=marker_id,
                ns="rvizcam_labels",
                scale=scale,
                color=color,
                label=label,
            )
            ros2_topic_pub(
                marker_topic, "visualization_msgs/msg/Marker", txt, launcher=launcher
            )
        result["marker_topic"] = marker_topic
    return result


def publish_goal(
    x: float,
    y: float,
    *,
    z: float = 0.0,
    yaw_deg: float = 0.0,
    frame: str = "map",
    topic: str = "/goal_pose",
    launcher: list[str] | None = None,
    show_marker: bool = False,
    marker_topic: str = "/rvizcam/markers",
    marker_id: int = 0,
    color: str = "green",
    scale: float = 0.3,
) -> dict[str, Any]:
    """Publish a 2D Goal Pose (PoseStamped) on `topic`."""
    msg = build_goal_msg(x, y, z, yaw_deg, frame)
    ros2_topic_pub(topic, "geometry_msgs/msg/PoseStamped", msg, launcher=launcher)
    result: dict[str, Any] = {
        "topic": topic,
        "type": "geometry_msgs/msg/PoseStamped",
        "frame": frame,
        "pose": [x, y, z, yaw_deg],
    }
    if show_marker:
        arrow = build_marker_msg(
            x,
            y,
            z,
            frame,
            marker_id=marker_id,
            scale=scale,
            color=color,
            marker_type="arrow",
            yaw_deg=yaw_deg,
        )
        ros2_topic_pub(marker_topic, "visualization_msgs/msg/Marker", arrow, launcher=launcher)
        result["marker_topic"] = marker_topic
    return result


def publish_initial_pose(
    x: float,
    y: float,
    *,
    yaw_deg: float = 0.0,
    frame: str = "map",
    topic: str = "/initialpose",
    launcher: list[str] | None = None,
    show_marker: bool = False,
    marker_topic: str = "/rvizcam/markers",
    marker_id: int = 0,
    color: str = "cyan",
    scale: float = 0.3,
) -> dict[str, Any]:
    """Publish a 2D Pose Estimate (PoseWithCovarianceStamped) on `topic`."""
    msg = build_initial_pose_msg(x, y, yaw_deg, frame)
    ros2_topic_pub(
        topic, "geometry_msgs/msg/PoseWithCovarianceStamped", msg, launcher=launcher
    )
    result: dict[str, Any] = {
        "topic": topic,
        "type": "geometry_msgs/msg/PoseWithCovarianceStamped",
        "frame": frame,
        "pose": [x, y, yaw_deg],
    }
    if show_marker:
        arrow = build_marker_msg(
            x,
            y,
            0.0,
            frame,
            marker_id=marker_id,
            scale=scale,
            color=color,
            marker_type="arrow",
            yaw_deg=yaw_deg,
        )
        ros2_topic_pub(marker_topic, "visualization_msgs/msg/Marker", arrow, launcher=launcher)
        result["marker_topic"] = marker_topic
    return result


def publish_marker(
    x: float,
    y: float,
    z: float = 0.0,
    *,
    frame: str = "map",
    topic: str = "/rvizcam/markers",
    marker_id: int = 0,
    ns: str = "rvizcam",
    scale: float = 0.25,
    color: str = "red",
    label: str | None = None,
    clear: bool = False,
    marker_type: str = "sphere",
    yaw_deg: float = 0.0,
    points: list[tuple[float, float, float]] | None = None,
    delete_id: int | None = None,
    launcher: list[str] | None = None,
) -> dict[str, Any]:
    """Publish a visible marker (sphere, arrow, line_strip, text), DELETE, or DELETEALL in RViz2."""
    if clear:
        msg = build_marker_msg(0.0, 0.0, 0.0, frame, marker_id=marker_id, ns=ns, clear=True)
        ros2_topic_pub(topic, "visualization_msgs/msg/Marker", msg, launcher=launcher)
        return {"topic": topic, "frame": frame, "action": "DELETEALL"}
    if delete_id is not None:
        msg = build_marker_msg(0.0, 0.0, 0.0, frame, ns=ns, delete_id=delete_id)
        ros2_topic_pub(topic, "visualization_msgs/msg/Marker", msg, launcher=launcher)
        return {"topic": topic, "frame": frame, "id": int(delete_id), "action": "DELETE"}

    marker = build_marker_msg(
        x,
        y,
        z,
        frame,
        marker_id=marker_id,
        ns=ns,
        scale=scale,
        color=color,
        marker_type=marker_type,
        yaw_deg=yaw_deg,
        points=points,
    )
    ros2_topic_pub(topic, "visualization_msgs/msg/Marker", marker, launcher=launcher)
    if label:
        txt = build_marker_msg(
            x,
            y,
            z + scale * 1.1,
            frame,
            marker_id=marker_id,
            ns="rvizcam_labels",
            scale=scale,
            color=color,
            label=label,
        )
        ros2_topic_pub(topic, "visualization_msgs/msg/Marker", txt, launcher=launcher)
    return {
        "topic": topic,
        "type": "visualization_msgs/msg/Marker",
        "frame": frame,
        "id": marker_id,
        "marker_type": marker_type,
        "point": [x, y, z],
        "color": color,
        "label": label,
    }


def publish_marker_array(
    markers: list[dict[str, Any]],
    *,
    topic: str = "/rvizcam/marker_array",
    launcher: list[str] | None = None,
) -> dict[str, Any]:
    """Publish a visualization_msgs/msg/MarkerArray payload on `topic`."""
    ros2_topic_pub(
        topic,
        "visualization_msgs/msg/MarkerArray",
        {"markers": markers},
        launcher=launcher,
    )
    return {
        "topic": topic,
        "type": "visualization_msgs/msg/MarkerArray",
        "count": len(markers),
    }
