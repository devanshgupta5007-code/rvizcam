"""rvizcheck: Static and live ROS 2 .rviz configuration auditor."""

from __future__ import annotations

import argparse
import copy
import json
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import yaml

from rvizcam import __version__
from rvizcam.config import load_config, parse_cmd_value, resolve_target
from rvizcam.rviz_yaml import (
    RvizDisplay,
    extract_displays,
    get_fixed_frame,
    load_rviz_yaml,
    save_rviz_yaml,
)

# Display classes that require a non-empty ROS topic when enabled
TOPIC_REQUIRED_CLASSES = {
    "rviz_default_plugins/LaserScan",
    "rviz_default_plugins/PointCloud",
    "rviz_default_plugins/PointCloud2",
    "rviz_default_plugins/Map",
    "rviz_default_plugins/Path",
    "rviz_default_plugins/Odometry",
    "rviz_default_plugins/Image",
    "rviz_default_plugins/Camera",
    "rviz_default_plugins/Marker",
    "rviz_default_plugins/MarkerArray",
    "rviz_default_plugins/Pose",
    "rviz_default_plugins/PoseArray",
    "rviz_default_plugins/Polygon",
    "rviz_default_plugins/Range",
    "rviz_default_plugins/RobotModel",
}

# Known ROS 1 plugin prefixes that fail to load in RViz2
ROS1_CLASS_PREFIXES = ("rviz/",)


@dataclass
class Issue:
    kind: str
    message: str


@dataclass
class AuditReport:
    rviz_path: str
    fixed_frame: str
    display_count: int
    enabled_displays: int
    live_checked: bool
    issues: list[Issue]

    @property
    def issue_count(self) -> int:
        return len(self.issues)

    def to_dict(self) -> dict[str, Any]:
        return {
            "rviz_path": self.rviz_path,
            "fixed_frame": self.fixed_frame,
            "display_count": self.display_count,
            "enabled_displays": self.enabled_displays,
            "live_checked": self.live_checked,
            "issue_count": self.issue_count,
            "issues": [asdict(i) for i in self.issues],
        }


def _is_robot_model_file(disp: RvizDisplay) -> bool:
    return (
        disp.class_name == "rviz_default_plugins/RobotModel"
        and str(disp.raw.get("Description Source") or "").strip() == "File"
    )


def _check_static(
    data: dict[str, Any],
    fixed_frame: str,
    displays: list[RvizDisplay],
    issues: list[Issue],
    base_dir: Path | None = None,
) -> None:
    if not fixed_frame:
        issues.append(Issue("MISSING_FIXED_FRAME", "Global Options -> Fixed Frame is empty"))

    if not displays:
        issues.append(Issue("NO_DISPLAYS", "Visualization Manager has no displays configured"))

    seen_names: set[str] = set()
    for disp in displays:
        if disp.name:
            if disp.name in seen_names:
                issues.append(Issue("DUPLICATE_DISPLAY", f"Duplicate display name: '{disp.name}'"))
            else:
                seen_names.add(disp.name)

        if disp.class_name.startswith(ROS1_CLASS_PREFIXES):
            issues.append(
                Issue(
                    "ROS1_PLUGIN",
                    f"Display '{disp.name}' uses ROS 1 class '{disp.class_name}' "
                    f"(use 'rviz_default_plugins/...' for RViz2)",
                )
            )

        if disp.enabled and _is_robot_model_file(disp):
            desc_file = str(disp.raw.get("Description File") or "").strip()
            p = Path(desc_file).expanduser() if desc_file else None
            exists = bool(
                p and (p.is_file() or (base_dir is not None and not p.is_absolute() and (base_dir / p).is_file()))
            )
            if not exists:
                issues.append(
                    Issue(
                        "MISSING_FILE",
                        f"Display '{disp.name}' (RobotModel) Description File not found: '{desc_file or '<empty>'}'",
                    )
                )
            continue

        if disp.enabled and disp.class_name in TOPIC_REQUIRED_CLASSES:
            if not disp.topic:
                issues.append(
                    Issue(
                        "MISSING_TOPIC",
                        f"Enabled display '{disp.name}' ({disp.class_name}) has an empty topic",
                    )
                )
            elif " " in disp.topic:
                issues.append(
                    Issue(
                        "INVALID_TOPIC",
                        f"Display '{disp.name}' topic contains whitespace: '{disp.topic}'",
                    )
                )

    vm = data.get("Visualization Manager") or {}
    cur_view = (vm.get("Views") or {}).get("Current") or {}
    vcls = str(cur_view.get("Class") or "")
    if vcls.startswith(ROS1_CLASS_PREFIXES):
        issues.append(
            Issue(
                "ROS1_PLUGIN",
                f"Current View uses ROS 1 class '{vcls}' (use 'rviz_default_plugins/...')",
            )
        )

    for tool in vm.get("Tools") or []:
        if isinstance(tool, dict):
            tcls = str(tool.get("Class") or "").strip()
            if tcls.startswith(ROS1_CLASS_PREFIXES):
                issues.append(
                    Issue(
                        "ROS1_PLUGIN",
                        f"Tool uses ROS 1 class '{tcls}' (use 'rviz_default_plugins/...')",
                    )
                )


def _run_ros2_cmd(launcher: list[str] | None, *args: str, timeout: float = 6.0) -> str | None:
    cmd = [*(launcher or []), "ros2", *args]
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            check=False,
            timeout=timeout,
        )
    except (subprocess.SubprocessError, OSError):
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout


def parse_topic_qos(topic_info_text: str) -> list[dict[str, str]]:
    """Extract publisher Reliability and Durability QoS from `ros2 topic info -v <topic>`."""
    pubs: list[dict[str, str]] = []
    current: dict[str, str] | None = None
    for line in topic_info_text.splitlines():
        stripped = line.strip()
        if stripped.startswith("Endpoint type:"):
            if "PUBLISHER" in stripped.upper():
                current = {}
                pubs.append(current)
            else:
                current = None
        elif current is not None:
            if stripped.startswith("Reliability:"):
                current["reliability"] = stripped.split(":", 1)[1].strip().upper()
            elif stripped.startswith("Durability:"):
                current["durability"] = stripped.split(":", 1)[1].strip().upper()
    return pubs


def parse_topic_qos_reliability(topic_info_text: str) -> list[str]:
    """Extract publisher Reliability QoS values from `ros2 topic info -v <topic>` output."""
    return [p["reliability"] for p in parse_topic_qos(topic_info_text) if "reliability" in p]


def _norm_qos(value: str | None, default: str) -> str:
    norm = (value or "").strip().upper().replace(" ", "_")
    return default if (not norm or norm == "SYSTEM_DEFAULT") else norm


def _check_live_ros2(
    fixed_frame: str,
    displays: list[RvizDisplay],
    issues: list[Issue],
    launcher: list[str] | None = None,
) -> None:
    topics_out = _run_ros2_cmd(launcher, "topic", "list")
    if topics_out is None:
        issues.append(
            Issue("ROS2_UNREACHABLE", "Could not run `ros2 topic list` (check ROS 2 env or --launcher)")
        )
        return

    active_topics = {ln.strip() for ln in topics_out.splitlines() if ln.strip()}

    to_inspect: list[tuple[RvizDisplay, str]] = []
    for disp in displays:
        if not disp.enabled or not disp.topic or _is_robot_model_file(disp):
            continue
        topic_norm = disp.topic if disp.topic.startswith("/") else f"/{disp.topic}"
        if topic_norm not in active_topics and disp.topic not in active_topics:
            issues.append(
                Issue(
                    "INACTIVE_TOPIC",
                    f"Display '{disp.name}' subscribes to '{topic_norm}', which is not in active ROS 2 topics",
                )
            )
            continue
        to_inspect.append((disp, topic_norm))

    unique_topics = list(dict.fromkeys(t for _, t in to_inspect))
    topic_info: dict[str, str | None] = {}
    if unique_topics:
        with ThreadPoolExecutor(max_workers=6) as pool:
            results = pool.map(
                lambda t: _run_ros2_cmd(launcher, "topic", "info", "-v", t),
                unique_topics,
            )
            topic_info = dict(zip(unique_topics, results))

    for disp, topic_norm in to_inspect:
        info_out = topic_info.get(topic_norm)
        if not info_out:
            continue
        pubs = parse_topic_qos(info_out)
        pub_rels = [_norm_qos(p.get("reliability"), "RELIABLE") for p in pubs if "reliability" in p]
        pub_durs = [_norm_qos(p.get("durability"), "VOLATILE") for p in pubs if "durability" in p]
        sub_rel = _norm_qos(disp.reliability, "RELIABLE")
        sub_dur = _norm_qos(disp.durability, "VOLATILE")
        if pub_rels and sub_rel == "RELIABLE" and any("BEST_EFFORT" in r for r in pub_rels):
            issues.append(
                Issue(
                    "QOS_MISMATCH",
                    f"Display '{disp.name}' ({topic_norm}) expects RELIABLE, "
                    "but an active publisher is BEST_EFFORT (RViz2 may drop messages)",
                )
            )
        if pub_durs and sub_dur == "TRANSIENT_LOCAL" and any("VOLATILE" in d for d in pub_durs):
            issues.append(
                Issue(
                    "QOS_DURABILITY_MISMATCH",
                    f"Display '{disp.name}' ({topic_norm}) expects TRANSIENT_LOCAL, "
                    "but an active publisher is VOLATILE",
                )
            )

    if fixed_frame and ("/tf" in active_topics or "/tf_static" in active_topics):
        tf_out = (
            _run_ros2_cmd(
                launcher,
                "topic",
                "echo",
                "--once",
                "--qos-durability",
                "transient_local",
                "/tf_static",
                timeout=3.0,
            )
            or ""
        )
        tf_dyn = _run_ros2_cmd(launcher, "topic", "echo", "--once", "/tf", timeout=3.0) or ""
        combined = tf_out + "\n" + tf_dyn
        if combined.strip():
            frames = {
                f.lstrip("/")
                for f in re.findall(r"(?:frame_id|child_frame_id):\s*['\"]?([^'\"\s]+)", combined)
            }
            if frames and fixed_frame.lstrip("/") not in frames:
                issues.append(
                    Issue(
                        "MISSING_TF_FRAME",
                        f"Fixed Frame '{fixed_frame}' not found in sampled /tf or /tf_static frames",
                    )
                )


def fix_rviz_yaml(data: dict[str, Any]) -> tuple[dict[str, Any], list[str]]:
    """Migrate ROS 1 `rviz/*` classes to `rviz_default_plugins/*` and strip topic whitespace."""
    fixed = copy.deepcopy(data)
    changes: list[str] = []

    def _migrate_class(item: dict[str, Any], label: str) -> None:
        cls = str(item.get("Class") or "").strip()
        if cls.startswith(ROS1_CLASS_PREFIXES):
            new_cls = "rviz_default_plugins/" + cls.split("/", 1)[1]
            item["Class"] = new_cls
            changes.append(f"{label}: {cls} -> {new_cls}")

    def _walk(items: list[Any]) -> None:
        for item in items:
            if not isinstance(item, dict):
                continue
            name = str(item.get("Name") or item.get("Class") or "Display")
            _migrate_class(item, f"Display '{name}'")
            for key in ("Topic", "Description Topic", "Marker Topic"):
                val = item.get(key)
                if isinstance(val, dict) and isinstance(val.get("Value"), str):
                    old = val["Value"]
                    cleaned = re.sub(r"\s+", "", old)
                    if cleaned != old:
                        val["Value"] = cleaned
                        changes.append(f"Display '{name}' {key}: '{old}' -> '{cleaned}'")
                elif isinstance(val, str):
                    cleaned = re.sub(r"\s+", "", val)
                    if cleaned != val:
                        item[key] = cleaned
                        changes.append(f"Display '{name}' {key}: '{val}' -> '{cleaned}'")
            if isinstance(item.get("Displays"), list):
                _walk(item["Displays"])

    vm = fixed.get("Visualization Manager") or {}
    if isinstance(vm.get("Displays"), list):
        _walk(vm["Displays"])
    cur_view = (vm.get("Views") or {}).get("Current")
    if isinstance(cur_view, dict):
        _migrate_class(cur_view, "Current View")
    for tool in vm.get("Tools") or []:
        if isinstance(tool, dict):
            _migrate_class(tool, "Tool")
    return fixed, changes


def audit_rviz(
    rviz_path: str | Path,
    *,
    live: bool = False,
    launcher: list[str] | None = None,
) -> AuditReport:
    """Audit an RViz2 .rviz file statically, and optionally against a live ROS 2 graph."""
    path = Path(rviz_path).resolve()
    data = load_rviz_yaml(path)
    fixed_frame = get_fixed_frame(data)
    displays = extract_displays(data)
    enabled_count = sum(1 for d in displays if d.enabled)

    issues: list[Issue] = []
    _check_static(data, fixed_frame, displays, issues, base_dir=path.parent)
    if live:
        _check_live_ros2(fixed_frame, displays, issues, launcher=launcher)

    return AuditReport(
        rviz_path=str(path),
        fixed_frame=fixed_frame,
        display_count=len(displays),
        enabled_displays=enabled_count,
        live_checked=live,
        issues=issues,
    )


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="rvizcheck",
        description="Static and live ROS 2 auditor for RViz2 (.rviz) configurations.",
    )
    ap.add_argument("--version", action="version", version=f"rvizcheck {__version__}")
    ap.add_argument("target", help="Path to .rviz file or profile name from config.toml")
    ap.add_argument("--config", help="Path to custom config.toml")
    ap.add_argument(
        "--live",
        action="store_true",
        help="Also verify topics, QoS compatibility, and TF frames against a live ROS 2 graph",
    )
    ap.add_argument(
        "--fix",
        action="store_true",
        help="Migrate ROS 1 rviz/* classes to rviz_default_plugins/* and strip topic whitespace",
    )
    ap.add_argument("--out", default=None, help="Output path for --fix (defaults to overwriting input)")
    ap.add_argument("--launcher", default=None, help="Wrapper command prefix for ros2")
    ap.add_argument("--json", action="store_true", dest="as_json", help="Print report as JSON")
    return ap


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        cfg = load_config(Path(args.config).expanduser() if args.config else None)
        rviz_path, prof = resolve_target(args.target, cfg)
        launcher = (
            parse_cmd_value(args.launcher)
            if args.launcher is not None
            else (prof.launcher if (prof and prof.launcher) else cfg.launcher)
        )
        if args.fix:
            data = load_rviz_yaml(rviz_path)
            fixed, changes = fix_rviz_yaml(data)
            out_path = Path(args.out).expanduser() if args.out else Path(rviz_path)
            if changes or args.out:
                save_rviz_yaml(fixed, out_path)
            if args.as_json:
                print(json.dumps({"out_path": str(out_path), "changes": changes}, indent=2))
            else:
                print(f"FIXED {out_path} ({len(changes)} change(s))")
                for ch in changes:
                    print(f"  - {ch}")
            return 0
        report = audit_rviz(rviz_path, live=args.live, launcher=launcher or None)
    except (FileNotFoundError, TypeError, ValueError, OSError, yaml.YAMLError) as exc:
        print(str(exc), file=sys.stderr)
        return 2

    if args.as_json:
        print(json.dumps(report.to_dict(), indent=2))
    else:
        print(f"=== rvizcheck: {Path(report.rviz_path).name} ({report.rviz_path}) ===")
        print(
            f"Fixed Frame: {report.fixed_frame or '<none>'} | "
            f"Displays: {report.enabled_displays}/{report.display_count} enabled | "
            f"Live: {'yes' if report.live_checked else 'no'} | "
            f"Issues: {report.issue_count}"
        )
        for iss in report.issues:
            print(f"  [{iss.kind}] {iss.message}")

    return 1 if report.issue_count > 0 else 0


if __name__ == "__main__":
    raise SystemExit(main())
