"""Lightweight stdio MCP server for rvizcam and rvizcheck."""

from __future__ import annotations

import argparse
import base64
import io
import json
import sys
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from typing import Any

from rvizcam import __version__
from rvizcam.check import audit_rviz
from rvizcam.cli import main as rvizcam_cli_main
from rvizcam.config import load_config, parse_cmd_value, resolve_target
from rvizcam.rviz_yaml import extract_displays, get_fixed_frame, load_rviz_yaml
from rvizcam.session import load_state

PROTOCOL_VERSION = "2024-11-05"

TOOLS: list[dict[str, Any]] = [
    {
        "name": "rvizcheck_audit",
        "description": "Audit a .rviz config statically (and optionally live against ROS 2 topics, QoS, and TF frames).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "target": {"type": "string", "description": "Path to .rviz file or profile name"},
                "live": {"type": "boolean", "default": False},
                "launcher": {"type": "string"},
            },
            "required": ["target"],
        },
    },
    {
        "name": "rvizcam_list",
        "description": "List fixed frame, displays, topics, and QoS policies from a .rviz file (defaults to active session).",
        "inputSchema": {
            "type": "object",
            "properties": {"target": {"type": "string"}},
        },
    },
    {
        "name": "rvizcam_open",
        "description": "Open RViz2 with a .rviz config or profile.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "target": {"type": "string"},
                "launcher": {"type": "string"},
                "headless": {"type": "boolean", "default": False},
            },
            "required": ["target"],
        },
    },
    {
        "name": "rvizcam_status",
        "description": "Return active RViz2 session status as JSON.",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "rvizcam_reload",
        "description": "Reload active RViz2 config and restore the last view.",
        "inputSchema": {
            "type": "object",
            "properties": {"out": {"type": "string"}},
        },
    },
    {
        "name": "rvizcam_look",
        "description": "Set RViz2 Orbit camera from (x, y, z) looking at target [tx, ty, tz] and capture PNG.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"},
                "z": {"type": "number"},
                "at": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                },
                "frame": {"type": "string", "default": "<Fixed Frame>"},
                "out": {"type": "string"},
                "return_image": {"type": "boolean", "default": False},
            },
            "required": ["x", "y", "z", "at"],
        },
    },
    {
        "name": "rvizcam_top",
        "description": "Capture a top-down orthographic RViz2 view (ideal for SLAM maps and Nav2 costmaps).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number", "default": 0.0},
                "y": {"type": "number", "default": 0.0},
                "scale": {"type": "number", "default": 40.0},
                "frame": {"type": "string", "default": "<Fixed Frame>"},
                "out": {"type": "string"},
                "return_image": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "rvizcam_orbit",
        "description": "Capture a 4-angle (0/90/180/270 deg) 2x2 RViz2 contact sheet.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "dist": {"type": "number", "default": 8.0},
                "pitch": {"type": "number", "default": 35.0},
                "frame": {"type": "string", "default": "<Fixed Frame>"},
                "out": {"type": "string"},
                "return_image": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "rvizcam_shot",
        "description": "Capture the current RViz2 viewport without changing the camera.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "out": {"type": "string"},
                "return_image": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "rvizcam_diff",
        "description": "Create a 3-panel BEFORE | AFTER | DIFF HEATMAP comparison PNG.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "before": {"type": "string"},
                "after": {"type": "string"},
                "out": {"type": "string"},
                "amplify": {"type": "number", "default": 4.0},
            },
            "required": ["before", "after", "out"],
        },
    },
    {
        "name": "rvizcam_point",
        "description": "Publish a PointStamped onto RViz2 (/clicked_point) and optionally drop a visible sphere/text marker.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"},
                "z": {"type": "number", "default": 0.0},
                "frame": {"type": "string"},
                "topic": {"type": "string", "default": "/clicked_point"},
                "show": {"type": "boolean", "default": False},
                "label": {"type": "string"},
                "color": {"type": "string", "default": "red"},
            },
            "required": ["x", "y"],
        },
    },
    {
        "name": "rvizcam_goal",
        "description": "Publish a 2D Goal Pose (PoseStamped) onto /goal_pose (Nav2).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"},
                "yaw": {"type": "number", "default": 0.0},
                "frame": {"type": "string"},
                "topic": {"type": "string", "default": "/goal_pose"},
            },
            "required": ["x", "y"],
        },
    },
    {
        "name": "rvizcam_pose",
        "description": "Publish a 2D Pose Estimate (PoseWithCovarianceStamped) onto /initialpose (AMCL/SLAM).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"},
                "yaw": {"type": "number", "default": 0.0},
                "frame": {"type": "string"},
                "topic": {"type": "string", "default": "/initialpose"},
            },
            "required": ["x", "y"],
        },
    },
    {
        "name": "rvizcam_marker",
        "description": "Place a visible sphere/label marker (or clear all markers) in RViz2.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number", "default": 0.0},
                "y": {"type": "number", "default": 0.0},
                "z": {"type": "number", "default": 0.0},
                "frame": {"type": "string"},
                "id": {"type": "integer", "default": 0},
                "color": {"type": "string", "default": "red"},
                "label": {"type": "string"},
                "clear": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "rvizcam_close",
        "description": "Close the active RViz2 session.",
        "inputSchema": {"type": "object", "properties": {}},
    },
]


def _run_cli_captured(argv: list[str]) -> tuple[int, str]:
    buf = io.StringIO()
    with redirect_stdout(buf), redirect_stderr(buf):
        try:
            rc = rvizcam_cli_main(argv)
        except SystemExit as exc:
            if isinstance(exc.code, int):
                rc = exc.code
            else:
                if exc.code:
                    buf.write(str(exc.code))
                rc = 1
    return rc, buf.getvalue().strip()


def _capture_result(rc: int, out: str, return_image: bool) -> dict[str, Any]:
    content: list[dict[str, Any]] = [
        {"type": "text", "text": out or ("OK" if rc == 0 else f"Exit {rc}")}
    ]
    if rc == 0 and return_image and out:
        img_path = Path(out.splitlines()[-1].strip())
        if img_path.is_file():
            encoded = base64.b64encode(img_path.read_bytes()).decode("ascii")
            content.append({"type": "image", "data": encoded, "mimeType": "image/png"})
    return {"content": content, "isError": rc != 0}


def dispatch_tool(name: str, args: dict[str, Any]) -> dict[str, Any]:
    if name == "rvizcheck_audit":
        cfg = load_config()
        rviz_path, prof = resolve_target(str(args["target"]), cfg)
        launcher = (
            parse_cmd_value(args.get("launcher"))
            if args.get("launcher")
            else (prof.launcher if (prof and prof.launcher) else cfg.launcher)
        )
        report = audit_rviz(rviz_path, live=bool(args.get("live", False)), launcher=launcher or None)
        return {
            "content": [{"type": "text", "text": json.dumps(report.to_dict(), indent=2)}],
            "isError": False,
        }

    if name == "rvizcam_list":
        cfg = load_config()
        target = args.get("target")
        if target:
            rviz_path, _ = resolve_target(str(target), cfg)
        else:
            rviz_path = load_state().get("rviz")
        if not rviz_path:
            return {
                "content": [
                    {
                        "type": "text",
                        "text": "No active .rviz session. Pass 'target' or call rvizcam_open.",
                    }
                ],
                "isError": True,
            }
        data = load_rviz_yaml(rviz_path)
        payload = {
            "fixed_frame": get_fixed_frame(data),
            "displays": [
                {
                    "name": d.name,
                    "class": d.class_name,
                    "enabled": d.enabled,
                    "topic": d.topic,
                    "reliability": d.reliability,
                }
                for d in extract_displays(data)
            ],
        }
        return {"content": [{"type": "text", "text": json.dumps(payload, indent=2)}], "isError": False}

    argv: list[str]
    return_image = False
    if name == "rvizcam_open":
        argv = ["open", str(args["target"])]
        if args.get("launcher"):
            argv.extend(["--launcher", str(args["launcher"])])
        if args.get("headless"):
            argv.append("--headless")
    elif name == "rvizcam_status":
        argv = ["status"]
    elif name == "rvizcam_reload":
        argv = ["reload"]
        if args.get("out"):
            argv.extend(["--out", str(args["out"])])
    elif name == "rvizcam_look":
        at = args["at"]
        argv = [
            "look",
            str(args["x"]),
            str(args["y"]),
            str(args["z"]),
            "--at",
            str(at[0]),
            str(at[1]),
            str(at[2]),
            "--frame",
            str(args.get("frame", "<Fixed Frame>")),
        ]
        if args.get("out"):
            argv.extend(["--out", str(args["out"])])
        return_image = bool(args.get("return_image", False))
    elif name == "rvizcam_top":
        argv = [
            "top",
            str(args.get("x", 0.0)),
            str(args.get("y", 0.0)),
            "--scale",
            str(args.get("scale", 40.0)),
            "--frame",
            str(args.get("frame", "<Fixed Frame>")),
        ]
        if args.get("out"):
            argv.extend(["--out", str(args["out"])])
        return_image = bool(args.get("return_image", False))
    elif name == "rvizcam_orbit":
        argv = [
            "orbit",
            "--dist",
            str(args.get("dist", 8.0)),
            "--pitch",
            str(args.get("pitch", 35.0)),
            "--frame",
            str(args.get("frame", "<Fixed Frame>")),
        ]
        if args.get("out"):
            argv.extend(["--out", str(args["out"])])
        return_image = bool(args.get("return_image", False))
    elif name == "rvizcam_shot":
        argv = ["shot"]
        if args.get("out"):
            argv.extend(["--out", str(args["out"])])
        return_image = bool(args.get("return_image", False))
    elif name == "rvizcam_diff":
        argv = [
            "diff",
            str(args["before"]),
            str(args["after"]),
            "--out",
            str(args["out"]),
            "--amplify",
            str(args.get("amplify", 4.0)),
        ]
    elif name == "rvizcam_point":
        argv = ["point", str(args["x"]), str(args["y"]), str(args.get("z", 0.0))]
        if args.get("frame"):
            argv.extend(["--frame", str(args["frame"])])
        if args.get("topic"):
            argv.extend(["--topic", str(args["topic"])])
        if args.get("show"):
            argv.append("--show")
        if args.get("label"):
            argv.extend(["--label", str(args["label"])])
        if args.get("color"):
            argv.extend(["--color", str(args["color"])])
    elif name == "rvizcam_goal":
        argv = ["goal", str(args["x"]), str(args["y"]), "--yaw", str(args.get("yaw", 0.0))]
        if args.get("frame"):
            argv.extend(["--frame", str(args["frame"])])
        if args.get("topic"):
            argv.extend(["--topic", str(args["topic"])])
    elif name == "rvizcam_pose":
        argv = ["pose", str(args["x"]), str(args["y"]), "--yaw", str(args.get("yaw", 0.0))]
        if args.get("frame"):
            argv.extend(["--frame", str(args["frame"])])
        if args.get("topic"):
            argv.extend(["--topic", str(args["topic"])])
    elif name == "rvizcam_marker":
        argv = ["marker", str(args.get("x", 0.0)), str(args.get("y", 0.0)), str(args.get("z", 0.0))]
        if args.get("frame"):
            argv.extend(["--frame", str(args["frame"])])
        if "id" in args:
            argv.extend(["--id", str(args["id"])])
        if args.get("color"):
            argv.extend(["--color", str(args["color"])])
        if args.get("label"):
            argv.extend(["--label", str(args["label"])])
        if args.get("clear"):
            argv.append("--clear")
    elif name == "rvizcam_close":
        argv = ["close"]
    else:
        return {"content": [{"type": "text", "text": f"Unknown tool: {name}"}], "isError": True}

    rc, out = _run_cli_captured(argv)
    return _capture_result(rc, out, return_image)


def handle_request(msg: dict[str, Any]) -> dict[str, Any] | None:
    method = msg.get("method")
    req_id = msg.get("id")
    params = msg.get("params") or {}

    if method == "notifications/initialized":
        return None
    if method == "ping":
        return {"jsonrpc": "2.0", "id": req_id, "result": {}}
    if method == "initialize":
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "protocolVersion": PROTOCOL_VERSION,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": "rvizcam-mcp", "version": __version__},
            },
        }
    if method == "tools/list":
        return {"jsonrpc": "2.0", "id": req_id, "result": {"tools": TOOLS}}
    if method == "tools/call":
        try:
            result = dispatch_tool(str(params.get("name", "")), params.get("arguments") or {})
        except Exception as exc:  # noqa: BLE001
            result = {"content": [{"type": "text", "text": str(exc)}], "isError": True}
        return {"jsonrpc": "2.0", "id": req_id, "result": result}

    if req_id is None:
        return None
    return {
        "jsonrpc": "2.0",
        "id": req_id,
        "error": {"code": -32601, "message": f"Method not found: {method}"},
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="rvizcam-mcp", description="Stdio MCP server for rvizcam/rvizcheck")
    ap.add_argument("--version", action="version", version=f"rvizcam-mcp {__version__}")
    ap.parse_args(argv)

    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except ValueError:
            err = {
                "jsonrpc": "2.0",
                "id": None,
                "error": {"code": -32700, "message": "Parse error"},
            }
            sys.stdout.write(json.dumps(err) + "\n")
            sys.stdout.flush()
            continue
        resp = handle_request(msg)
        if resp is not None:
            sys.stdout.write(json.dumps(resp) + "\n")
            sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
