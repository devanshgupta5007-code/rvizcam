"""Command-line interface for rvizcam."""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import yaml

from rvizcam import __version__
from rvizcam.backends import VALID_BACKENDS
from rvizcam.config import (
    RvizcamConfig,
    get_shot_dir,
    load_config,
    parse_cmd_value,
    resolve_target,
)
from rvizcam.publish import (
    COLOR_MAP,
    publish_goal,
    publish_initial_pose,
    publish_marker,
    publish_point,
)
from rvizcam.rviz_yaml import (
    apply_display_overrides,
    camera_look_to_orbit,
    extract_displays,
    get_fixed_frame,
    load_rviz_yaml,
    save_rviz_yaml,
)
from rvizcam.session import (
    apply_view_and_capture,
    capture,
    close_session,
    get_status,
    load_state,
    open_session,
)
from rvizcam.visual import load_batch_spec, render_diff, stitch_turntable


def _launcher_arg(args: argparse.Namespace) -> list[str] | None:
    raw = getattr(args, "launcher", None)
    return parse_cmd_value(raw) if raw is not None else None


def _crop_flag(args: argparse.Namespace, cfg: RvizcamConfig) -> bool:
    if getattr(args, "no_crop", False) or getattr(args, "hide_panels", False):
        return False
    return cfg.crop_panels


def _parse_csv(value: str | None) -> list[str] | None:
    if not value:
        return None
    items = [s.strip() for s in value.split(",") if s.strip()]
    return items or None


def _display_override_kwargs(args: argparse.Namespace) -> dict[str, Any]:
    return {
        "only": _parse_csv(getattr(args, "only", None)),
        "hide": _parse_csv(getattr(args, "hide", None)),
        "fixed_frame": getattr(args, "fixed_frame", None),
        "hide_panels": bool(getattr(args, "hide_panels", False)),
    }


def cmd_open(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    rviz_override: str | None = None
    if args.auto_markers:
        rviz_path, _ = resolve_target(args.target, cfg)
        patched = apply_display_overrides(
            load_rviz_yaml(rviz_path), ensure_marker_topic="/rvizcam/markers"
        )
        rviz_override = str(save_rviz_yaml(patched, get_shot_dir() / "active_view.rviz"))
    st = open_session(
        args.target,
        cfg,
        ws=args.ws,
        launcher_override=_launcher_arg(args),
        backend_override=args.backend,
        cwd_override=args.cwd,
        timeout=args.timeout,
        headless=args.headless,
        software_gl=args.software_gl,
        rviz_override=rviz_override,
    )
    disp = f" display={st['display']}" if st.get("display") else ""
    print(
        f"READY target={st['target']} pid={st['pid']} win={st.get('win') or 'none'}{disp}"
    )
    return 0


def cmd_close(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    close_session()
    print("CLOSED")
    return 0


def cmd_status(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    print(json.dumps(get_status(), indent=2))
    return 0


def cmd_list(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    if args.target:
        rviz_path, _ = resolve_target(args.target, cfg)
    else:
        st = load_state()
        rviz_path = st.get("rviz")
    if not rviz_path or not os.path.isfile(rviz_path):
        sys.exit("rvizcam: no active .rviz file. Pass a .rviz path or run 'rvizcam open <file.rviz>'.")
    data = load_rviz_yaml(rviz_path)
    print(f"Fixed Frame: {get_fixed_frame(data) or '<none>'}")
    for d in extract_displays(data):
        status = "ON " if d.enabled else "OFF"
        topic = d.topic or "-"
        qos = d.reliability or "-"
        print(f"  [{status}] {d.name:24s} {d.class_name:34s} topic={topic} qos={qos}")
    return 0


def cmd_look(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    st = load_state()
    focal, dist, yaw_deg, pitch_deg = camera_look_to_orbit(
        (args.x, args.y, args.z), tuple(args.at)
    )
    p = apply_view_and_capture(
        st,
        cfg,
        view_mode="orbit",
        view_params={
            "focal_point": focal,
            "distance": dist,
            "yaw_deg": yaw_deg,
            "pitch_deg": pitch_deg,
            "target_frame": args.frame,
        },
        out_path=args.out,
        backend_override=args.backend,
        launcher_override=_launcher_arg(args),
        crop_panels=_crop_flag(args, cfg),
        **_display_override_kwargs(args),
    )
    print(p)
    return 0


def cmd_top(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    st = load_state()
    p = apply_view_and_capture(
        st,
        cfg,
        view_mode="top",
        view_params={
            "x": args.x,
            "y": args.y,
            "scale": args.scale,
            "angle_deg": args.angle,
            "target_frame": args.frame,
        },
        out_path=args.out,
        backend_override=args.backend,
        launcher_override=_launcher_arg(args),
        crop_panels=_crop_flag(args, cfg),
        **_display_override_kwargs(args),
    )
    print(p)
    return 0


def cmd_orbit(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    from PIL import Image, ImageDraw

    st = load_state()
    focal = tuple(args.at)
    tiles = []
    ctx = (
        contextlib.nullcontext(None)
        if args.keep_frames
        else tempfile.TemporaryDirectory(prefix="rvizcam_orbit_")
    )
    with ctx as tmpdir:
        for i, yaw_deg in enumerate((0, 90, 180, 270)):
            frame_out = str(Path(tmpdir) / f"tile_{i}.png") if tmpdir else None
            p = apply_view_and_capture(
                load_state() or st,
                cfg,
                view_mode="orbit",
                view_params={
                    "focal_point": focal,
                    "distance": args.dist,
                    "yaw_deg": float(yaw_deg),
                    "pitch_deg": args.pitch,
                    "target_frame": args.frame,
                },
                out_path=frame_out,
                backend_override=args.backend,
                launcher_override=_launcher_arg(args),
                crop_panels=_crop_flag(args, cfg),
                **_display_override_kwargs(args),
            )
            with Image.open(p) as raw_im:
                im = raw_im.convert("RGB").resize((640, 420), Image.Resampling.LANCZOS)
            draw = ImageDraw.Draw(im)
            label = f"{args.frame}  yaw={yaw_deg} deg"
            box_w = max(210, 8 * len(label) + 16)
            draw.rectangle((0, 0, box_w, 28), fill=(18, 22, 28))
            draw.text((10, 7), label, fill=(245, 245, 245))
            tiles.append(im)

    sheet = Image.new("RGB", (1280, 840))
    for i, im in enumerate(tiles):
        sheet.paste(im, ((i % 2) * 640, (i // 2) * 420))

    shot_dir = get_shot_dir()
    shot_dir.mkdir(parents=True, exist_ok=True)
    outp = args.out or str(shot_dir / f"orbit_{int(time.time())}.png")
    Path(outp).parent.mkdir(parents=True, exist_ok=True)
    sheet.save(outp)
    print(outp)
    return 0


def cmd_spin(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    st = load_state()
    focal = tuple(args.at)
    n = max(4, args.steps)
    frames: list[str] = []
    ctx = (
        contextlib.nullcontext(None)
        if args.keep_frames
        else tempfile.TemporaryDirectory(prefix="rvizcam_spin_")
    )
    with ctx as tmpdir:
        for i in range(n):
            yaw_deg = 360.0 * i / n
            frame_out = str(Path(tmpdir) / f"frame_{i:03d}.png") if tmpdir else None
            p = apply_view_and_capture(
                load_state() or st,
                cfg,
                view_mode="orbit",
                view_params={
                    "focal_point": focal,
                    "distance": args.dist,
                    "yaw_deg": yaw_deg,
                    "pitch_deg": args.pitch,
                    "target_frame": args.frame,
                },
                out_path=frame_out,
                backend_override=args.backend,
                launcher_override=_launcher_arg(args),
                crop_panels=_crop_flag(args, cfg),
                **_display_override_kwargs(args),
            )
            frames.append(p)

        shot_dir = get_shot_dir()
        shot_dir.mkdir(parents=True, exist_ok=True)
        outp = args.out or str(shot_dir / f"spin_{int(time.time())}.gif")
        result = stitch_turntable(frames, outp, fps=args.fps, width=args.width)
    print(result)
    return 0


def cmd_shot(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    st = load_state()
    overrides = _display_override_kwargs(args)
    if any(overrides.values()):
        p = apply_view_and_capture(
            st,
            cfg,
            view_mode="keep",
            view_params={},
            out_path=args.out,
            backend_override=args.backend,
            launcher_override=_launcher_arg(args),
            crop_panels=_crop_flag(args, cfg),
            **overrides,
        )
    else:
        p = capture(
            st,
            args.out,
            backend_override=args.backend,
            crop_panels=_crop_flag(args, cfg),
        )
    print(p)
    return 0


def cmd_reload(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    st = load_state()
    target = st.get("target") or st.get("rviz")
    if not target:
        sys.exit("rvizcam: no previous session to reload.")
    cli_l = _launcher_arg(args)
    launcher_ov = cli_l if cli_l is not None else st.get("launcher")
    overrides = _display_override_kwargs(args)
    last_view = st.get("last_view")
    if last_view or any(overrides.values()):
        p = apply_view_and_capture(
            st,
            cfg,
            view_mode=last_view["mode"] if last_view else "keep",
            view_params=last_view["params"] if last_view else {},
            out_path=args.out,
            backend_override=args.backend,
            launcher_override=launcher_ov,
            crop_panels=_crop_flag(args, cfg),
            **overrides,
        )
        print(p)
        return 0

    ws = int(st["ws"]) if st.get("ws") is not None else None
    st2 = open_session(
        target,
        cfg,
        ws=ws,
        launcher_override=launcher_ov,
        backend_override=args.backend or st.get("backend"),
        cwd_override=st.get("cwd"),
        headless=bool(st.get("headless", False)),
        software_gl=bool(st.get("software_gl", False)),
    )
    if args.out:
        print(capture(st2, args.out, backend_override=args.backend, crop_panels=_crop_flag(args, cfg)))
    else:
        print(f"RELOADED target={target} pid={st2['pid']}")
    return 0


def cmd_batch(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    st = load_state()
    views = load_batch_spec(args.spec)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    overrides = _display_override_kwargs(args)

    for idx, v in enumerate(views):
        vname = str(v.get("name") or f"view_{idx:02d}")
        mode = str(v.get("mode") or "orbit")
        dest = str(out_dir / f"{vname}.png")
        if mode == "look":
            focal, dist, yaw_deg, pitch_deg = camera_look_to_orbit(
                tuple(float(c) for c in v["cam"]),
                tuple(float(c) for c in v["at"]),
            )
            params = {
                "focal_point": focal,
                "distance": dist,
                "yaw_deg": yaw_deg,
                "pitch_deg": pitch_deg,
                "target_frame": str(v.get("frame", "<Fixed Frame>")),
            }
            vmode = "orbit"
        elif mode == "orbit":
            params = {
                "focal_point": tuple(float(c) for c in v.get("at", [0.0, 0.0, 0.0])),
                "distance": float(v.get("dist", 8.0)),
                "yaw_deg": float(v.get("yaw", 45.0)),
                "pitch_deg": float(v.get("pitch", 35.0)),
                "target_frame": str(v.get("frame", "<Fixed Frame>")),
            }
            vmode = "orbit"
        elif mode == "top":
            params = {
                "x": float(v.get("x", 0.0)),
                "y": float(v.get("y", 0.0)),
                "scale": float(v.get("scale", 40.0)),
                "angle_deg": float(v.get("angle", 0.0)),
                "target_frame": str(v.get("frame", "<Fixed Frame>")),
            }
            vmode = "top"
        else:
            raise ValueError(f"rvizcam: unsupported batch view mode '{mode}' in '{vname}'")

        p = apply_view_and_capture(
            load_state() or st,
            cfg,
            view_mode=vmode,
            view_params=params,
            out_path=dest,
            backend_override=args.backend,
            launcher_override=_launcher_arg(args),
            crop_panels=_crop_flag(args, cfg),
            **overrides,
        )
        print(p)
    return 0


def _effective_launcher(args: argparse.Namespace, cfg: RvizcamConfig) -> list[str] | None:
    cli_l = _launcher_arg(args)
    if cli_l is not None:
        return cli_l
    st = load_state()
    return st.get("launcher") or cfg.launcher or None


def _effective_frame(frame_arg: str | None) -> str:
    if frame_arg:
        return frame_arg
    st = load_state()
    rviz_path = st.get("rviz")
    if rviz_path and os.path.isfile(rviz_path):
        try:
            ff = get_fixed_frame(load_rviz_yaml(rviz_path))
            if ff:
                return ff
        except (OSError, TypeError, ValueError):
            pass
    return "map"


def cmd_point(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    res = publish_point(
        args.x,
        args.y,
        args.z,
        frame=_effective_frame(args.frame),
        topic=args.topic,
        launcher=_effective_launcher(args, cfg),
        show_marker=args.show,
        marker_topic=args.marker_topic,
        marker_id=args.id,
        color=args.color,
        scale=args.scale,
        label=args.label,
    )
    print(json.dumps(res, indent=2))
    return 0


def cmd_goal(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    res = publish_goal(
        args.x,
        args.y,
        z=args.z,
        yaw_deg=args.yaw,
        frame=_effective_frame(args.frame),
        topic=args.topic,
        launcher=_effective_launcher(args, cfg),
        show_marker=args.show,
    )
    print(json.dumps(res, indent=2))
    return 0


def cmd_pose(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    res = publish_initial_pose(
        args.x,
        args.y,
        yaw_deg=args.yaw,
        frame=_effective_frame(args.frame),
        topic=args.topic,
        launcher=_effective_launcher(args, cfg),
        show_marker=args.show,
    )
    print(json.dumps(res, indent=2))
    return 0


def cmd_marker(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    res = publish_marker(
        args.x,
        args.y,
        args.z,
        frame=_effective_frame(args.frame),
        topic=args.topic,
        marker_id=args.id,
        scale=args.scale,
        color=args.color,
        label=args.label,
        clear=args.clear,
        delete_id=args.delete,
        launcher=_effective_launcher(args, cfg),
    )
    print(json.dumps(res, indent=2))
    return 0


def cmd_diff(args: argparse.Namespace, cfg: RvizcamConfig) -> int:
    metrics = render_diff(args.before, args.after, args.out, amplify=args.amplify)
    print(json.dumps(metrics, indent=2))
    return 0


def _add_display_flags(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--hide-panels", action="store_true", help="Hide RViz2 dock panels via YAML")
    parser.add_argument("--only", default=None, help="Comma-separated display names to keep enabled")
    parser.add_argument("--hide", default=None, help="Comma-separated display names to disable")
    parser.add_argument("--fixed-frame", default=None, help="Override Global Options -> Fixed Frame")


def _add_capture_flags(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--out", help="Output file path")
    parser.add_argument("--backend", choices=VALID_BACKENDS, default=None, help="Screenshot backend")
    parser.add_argument("--launcher", default=None, help="Wrapper command prefix for rviz2")
    parser.add_argument("--no-crop", action="store_true", help="Disable RViz2 side-panel cropping")
    _add_display_flags(parser)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="rvizcam",
        description="Portable RViz2 camera CLI for scripted views, contact sheets, and visual diffs.",
    )
    ap.add_argument("--version", action="version", version=f"rvizcam {__version__}")
    ap.add_argument("--config", help="Path to custom config.toml")
    ap.add_argument("--session", default=None, help="Named session (sets RVIZCAM_SESSION)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("open", help="Open RViz2 with a .rviz config or profile")
    p.add_argument("target", help="Path to .rviz file or profile name")
    p.add_argument("--ws", type=int, default=None, help="Optional Hyprland workspace number")
    p.add_argument("--launcher", default=None, help="Wrapper command prefix for rviz2")
    p.add_argument("--backend", choices=VALID_BACKENDS, default=None, help="Screenshot backend")
    p.add_argument("--cwd", default=None, help="Working directory")
    p.add_argument("--timeout", type=float, default=25.0, help="Startup timeout in seconds")
    p.add_argument("--headless", action="store_true", help="Run RViz2 under a private Xvfb display")
    p.add_argument("--software-gl", action="store_true", help="Set LIBGL_ALWAYS_SOFTWARE=1")
    p.add_argument("--auto-markers", action="store_true", help="Ensure /rvizcam/markers display exists")
    p.set_defaults(fn=cmd_open)

    p = sub.add_parser("close", help="Close active RViz2 session")
    p.set_defaults(fn=cmd_close)

    p = sub.add_parser("status", help="Show active RViz2 session status as JSON")
    p.set_defaults(fn=cmd_status)

    p = sub.add_parser("list", help="List displays, topics, and QoS from a .rviz config")
    p.add_argument("target", nargs="?", default=None, help="Optional .rviz path or profile name")
    p.set_defaults(fn=cmd_list)

    p = sub.add_parser("look", help="Set RViz2 Orbit camera from (X, Y, Z) looking at --at TX TY TZ")
    p.add_argument("x", type=float)
    p.add_argument("y", type=float)
    p.add_argument("z", type=float)
    p.add_argument("--at", nargs=3, type=float, required=True, metavar=("TX", "TY", "TZ"))
    p.add_argument("--frame", default="<Fixed Frame>", help="Target TF frame")
    _add_capture_flags(p)
    p.set_defaults(fn=cmd_look)

    p = sub.add_parser("top", help="Top-down orthographic RViz2 view")
    p.add_argument("x", type=float, nargs="?", default=0.0)
    p.add_argument("y", type=float, nargs="?", default=0.0)
    p.add_argument("--scale", type=float, default=40.0, help="Pixels per meter zoom scale")
    p.add_argument("--angle", type=float, default=0.0, help="Rotation angle in degrees")
    p.add_argument("--frame", default="<Fixed Frame>", help="Target TF frame")
    _add_capture_flags(p)
    p.set_defaults(fn=cmd_top)

    p = sub.add_parser("orbit", help="Capture 4-angle (0/90/180/270 deg) 2x2 RViz2 contact sheet")
    p.add_argument("--at", nargs=3, type=float, default=[0.0, 0.0, 0.0], metavar=("TX", "TY", "TZ"))
    p.add_argument("--dist", type=float, default=8.0, help="Camera distance in meters")
    p.add_argument("--pitch", type=float, default=35.0, help="Elevation pitch in degrees")
    p.add_argument("--frame", default="<Fixed Frame>", help="Target TF frame (e.g. base_link)")
    p.add_argument("--keep-frames", action="store_true", help="Keep intermediate frame PNGs")
    _add_capture_flags(p)
    p.set_defaults(fn=cmd_orbit)

    p = sub.add_parser("spin", help="Capture a 360-degree animated GIF or MP4 turntable")
    p.add_argument("--at", nargs=3, type=float, default=[0.0, 0.0, 0.0], metavar=("TX", "TY", "TZ"))
    p.add_argument("--dist", type=float, default=8.0, help="Camera distance in meters")
    p.add_argument("--pitch", type=float, default=35.0, help="Elevation pitch in degrees")
    p.add_argument("--frame", default="<Fixed Frame>", help="Target TF frame")
    p.add_argument("--steps", type=int, default=12, help="Number of frames around 360 deg")
    p.add_argument("--fps", type=int, default=6, help="Output frames per second")
    p.add_argument("--width", type=int, default=800, help="Output width in pixels")
    p.add_argument("--keep-frames", action="store_true", help="Keep intermediate frame PNGs")
    _add_capture_flags(p)
    p.set_defaults(fn=cmd_spin)

    p = sub.add_parser("shot", help="Capture current RViz2 view without changing camera")
    _add_capture_flags(p)
    p.set_defaults(fn=cmd_shot)

    p = sub.add_parser("reload", help="Reload active RViz2 config and restore last view")
    _add_capture_flags(p)
    p.set_defaults(fn=cmd_reload)

    p = sub.add_parser("batch", help="Capture multiple RViz2 views from a TOML or JSON manifest")
    p.add_argument("spec", help="Path to batch viewpoints .toml or .json")
    p.add_argument("--out-dir", required=True, help="Output directory for PNGs")
    p.add_argument("--backend", choices=VALID_BACKENDS, default=None)
    p.add_argument("--launcher", default=None)
    p.add_argument("--no-crop", action="store_true")
    _add_display_flags(p)
    p.set_defaults(fn=cmd_batch)

    p = sub.add_parser("diff", help="Create a 3-panel BEFORE | AFTER | DIFF HEATMAP comparison PNG")
    p.add_argument("before", help="Before PNG path")
    p.add_argument("after", help="After PNG path")
    p.add_argument("--out", required=True, help="Output PNG path")
    p.add_argument("--amplify", type=float, default=4.0, help="Heatmap amplification factor")
    p.set_defaults(fn=cmd_diff)

    p = sub.add_parser(
        "point",
        help="Publish a PointStamped onto RViz2 (/clicked_point) and optionally place a visible marker",
    )
    p.add_argument("x", type=float)
    p.add_argument("y", type=float)
    p.add_argument("z", type=float, nargs="?", default=0.0)
    p.add_argument("--frame", default=None, help="TF frame_id (default: active .rviz Fixed Frame or 'map')")
    p.add_argument("--topic", default="/clicked_point", help="ROS 2 PointStamped topic")
    p.add_argument("--show", action="store_true", help="Also publish a visible sphere marker in RViz2")
    p.add_argument("--marker-topic", default="/rvizcam/markers", help="Marker topic when --show or --label is set")
    p.add_argument("--id", type=int, default=0, help="Marker ID")
    p.add_argument("--color", default="red", help=f"Marker color ({', '.join(COLOR_MAP)} or r,g,b)")
    p.add_argument("--scale", type=float, default=0.25, help="Marker sphere diameter in meters")
    p.add_argument("--label", default=None, help="Optional floating text label above the point")
    p.add_argument("--launcher", default=None, help="Wrapper command prefix for ros2")
    p.set_defaults(fn=cmd_point)

    p = sub.add_parser("goal", help="Publish a 2D Goal Pose (PoseStamped) onto /goal_pose")
    p.add_argument("x", type=float)
    p.add_argument("y", type=float)
    p.add_argument("--z", type=float, default=0.0)
    p.add_argument("--yaw", type=float, default=0.0, help="Goal yaw in degrees")
    p.add_argument("--frame", default=None, help="TF frame_id (default: active .rviz Fixed Frame or 'map')")
    p.add_argument("--topic", default="/goal_pose", help="ROS 2 PoseStamped topic")
    p.add_argument("--show", action="store_true", help="Also publish an oriented ARROW marker")
    p.add_argument("--launcher", default=None, help="Wrapper command prefix for ros2")
    p.set_defaults(fn=cmd_goal)

    p = sub.add_parser("pose", help="Publish a 2D Pose Estimate (PoseWithCovarianceStamped) onto /initialpose")
    p.add_argument("x", type=float)
    p.add_argument("y", type=float)
    p.add_argument("--yaw", type=float, default=0.0, help="Initial pose yaw in degrees")
    p.add_argument("--frame", default=None, help="TF frame_id (default: active .rviz Fixed Frame or 'map')")
    p.add_argument("--topic", default="/initialpose", help="ROS 2 PoseWithCovarianceStamped topic")
    p.add_argument("--show", action="store_true", help="Also publish an oriented ARROW marker")
    p.add_argument("--launcher", default=None, help="Wrapper command prefix for ros2")
    p.set_defaults(fn=cmd_pose)

    p = sub.add_parser("marker", help="Place a visible sphere/text marker (or --clear all) in RViz2")
    p.add_argument("x", type=float, nargs="?", default=0.0)
    p.add_argument("y", type=float, nargs="?", default=0.0)
    p.add_argument("z", type=float, nargs="?", default=0.0)
    p.add_argument("--frame", default=None, help="TF frame_id (default: active .rviz Fixed Frame or 'map')")
    p.add_argument("--topic", default="/rvizcam/markers", help="ROS 2 Marker topic")
    p.add_argument("--id", type=int, default=0, help="Marker ID")
    p.add_argument("--color", default="red", help=f"Marker color ({', '.join(COLOR_MAP)} or r,g,b)")
    p.add_argument("--scale", type=float, default=0.25, help="Marker size in meters")
    p.add_argument("--label", default=None, help="Optional floating text label")
    p.add_argument("--clear", action="store_true", help="Clear all rvizcam markers (DELETEALL)")
    p.add_argument("--delete", type=int, default=None, metavar="ID", help="Delete a single marker by ID")
    p.add_argument("--launcher", default=None, help="Wrapper command prefix for ros2")
    p.set_defaults(fn=cmd_marker)

    return ap


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.session:
            os.environ["RVIZCAM_SESSION"] = args.session
        cfg = load_config(Path(args.config).expanduser() if args.config else None)
        return int(args.fn(args, cfg) or 0)
    except (
        FileNotFoundError,
        RuntimeError,
        TimeoutError,
        subprocess.TimeoutExpired,
        TypeError,
        ValueError,
        OSError,
        yaml.YAMLError,
    ) as exc:
        print(str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
