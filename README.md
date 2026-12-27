# rvizcam

Portable RViz2 camera CLI (`rvizcam`), static and live ROS 2 `.rviz` auditor (`rvizcheck`), and stdio MCP server (`rvizcam-mcp`).

Sister project to [gzcam](https://github.com/devanshgupta5007-code/gzcam) (Gazebo Sim camera CLI and static SDF auditor).

![rvizcam live RViz2 capture](docs/demo_shot.png)

## Features

### `rvizcheck` — Static & Live ROS 2 `.rviz` Auditor
- **Static YAML checks** (milliseconds, no ROS 2 needed): flags missing Fixed Frame, ROS 1 plugin class names (`rviz/...` instead of `rviz_default_plugins/...`), empty or invalid topics on enabled displays, and duplicate display names.
- **Live ROS 2 graph checks (`--live`)**: compares every enabled `.rviz` display against active `ros2 topic list`, checks Fixed Frame presence in `/tf` & `/tf_static`, and flags **QoS reliability mismatches** (e.g. `BEST_EFFORT` sensor publishers vs `RELIABLE` RViz2 displays).
- **CI ready**: exit code `1` on issues and `--json` output.

### `rvizcam` — Scripted RViz2 Camera CLI
- **Session management**: `open`, `close`, `status`, `list`, `reload` (direct `rviz2` by default, or `--launcher` / `RVIZCAM_LAUNCHER` for Docker, Distrobox, or ROS 2 scripts, plus `--headless` via `xvfb-run`).
- **Camera views & contact sheets**: `look`, `top` (TopDownOrtho for SLAM maps & Nav2 costmaps), `orbit` (4-angle 2x2 labeled sheet), `spin` (360-deg GIF/MP4 turntable), `shot`, `batch`, and `diff` (3-panel `BEFORE | AFTER | DIFF HEATMAP`).
- **Pluggable capture backends**: `hypruse` (Hyprland), `grim` (Wayland), `scrot` + `xdotool` (X11), and ImageMagick `import` (X11 / Xvfb).

### `rvizcam-mcp` & Agent Skill
- Zero-extra-dependency stdio MCP server (`rvizcam-mcp`) exposing `rvizcheck_audit`, `rvizcam_list`, `rvizcam_open`, `rvizcam_top`, `rvizcam_orbit`, `rvizcam_shot`, and `rvizcam_close`.
- Drop-in agent skill at [`skill/SKILL.md`](skill/SKILL.md).

## Installation

```bash
uv tool install git+https://github.com/devanshgupta5007-code/rvizcam
# Or editable local install:
uv tool install --editable .
```

## Quick Start

```bash
# Static audit on bundled examples (no ROS 2 needed)
rvizcheck examples/demo.rviz
rvizcheck examples/buggy.rviz

# Live ROS 2 topic, QoS, and TF audit
rvizcheck path/to/nav2.rviz --live

# Open RViz2 and capture views
rvizcam open examples/demo.rviz
rvizcam list
rvizcam top 0 0 --scale 35 --out map_top.png
rvizcam orbit --frame base_link --dist 6.0 --out orbit.png
rvizcam diff before.png after.png --out diff.png
rvizcam close
```

## Configuration (`~/.config/rvizcam/config.toml`)

```toml
launcher = ""         # optional wrapper, e.g. "distrobox enter ros2-humble --"
backend = "auto"      # auto | hypruse | grim | scrot | import
crop_panels = true
settle_time = 1.5

[profiles.nav2]
rviz = "/path/to/nav2.rviz"
```

## License

MIT — see [LICENSE](LICENSE).
