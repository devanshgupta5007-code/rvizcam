"""Pluggable screenshot and window-management backends for rvizcam.

Supported backends:
  - hypruse: Hyprland Wayland window capture via `hypruse`
  - grim:    Wayland capture via `grim` (uses `hyprctl` window geometry on Hyprland)
  - scrot:   X11 window/screen capture via `xdotool` + `scrot`
  - import:  X11 / Xvfb capture via ImageMagick `import`
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

VALID_BACKENDS = ("auto", "hypruse", "grim", "scrot", "import")


def _has_cmd(name: str) -> bool:
    return shutil.which(name) is not None


def _is_hyprland() -> bool:
    return bool(os.environ.get("HYPRLAND_INSTANCE_SIGNATURE"))


def _is_wayland() -> bool:
    return bool(os.environ.get("WAYLAND_DISPLAY"))


def _is_x11(display: str | None = None) -> bool:
    return bool(display or os.environ.get("DISPLAY"))


def _find_hypr_client(ws: str | int | None = None) -> dict | None:
    if not (_is_hyprland() and _has_cmd("hyprctl")):
        return None
    try:
        clients = json.loads(
            subprocess.check_output(
                ["hyprctl", "clients", "-j"], text=True, stderr=subprocess.DEVNULL
            )
        )
    except (subprocess.SubprocessError, OSError, ValueError):
        return None
    title_hit: dict | None = None
    for c in clients:
        if ws is not None and str((c.get("workspace") or {}).get("id")) != str(ws):
            continue
        cls = (c.get("class") or "").lower()
        title = c.get("title") or ""
        if "rviz2" in cls:
            return c
        if title_hit is None and "RViz" in title:
            title_hit = c
    return title_hit


def find_rviz_window(ws: str | int | None = None, display: str | None = None) -> str | None:
    """Find a running RViz2 window ID using the active desktop's tool if available."""
    if not display and _is_hyprland():
        client = _find_hypr_client(ws)
        if client and client.get("address"):
            return str(client["address"])
        if _has_cmd("hypruse"):
            try:
                out = subprocess.check_output(
                    ["hypruse", "desktop"], text=True, stderr=subprocess.DEVNULL
                )
            except (subprocess.SubprocessError, OSError):
                out = ""
            for line in out.splitlines():
                if "RViz" in line:
                    parts = line.split()
                    if len(parts) < 2:
                        continue
                    if ws is None or (len(parts) > 3 and parts[2] == "ws" and parts[3] == str(ws)):
                        return parts[1]

    if _is_x11(display) and _has_cmd("xdotool"):
        env = os.environ.copy()
        if display:
            env["DISPLAY"] = display
        for args in (("--class", "rviz2"), ("--name", "RViz")):
            try:
                out = subprocess.check_output(
                    ["xdotool", "search", *args],
                    text=True,
                    env=env,
                    stderr=subprocess.DEVNULL,
                )
                lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
                if not lines:
                    continue
                if args == ("--class", "rviz2"):
                    return lines[-1]
                # xdotool --name matches case-insensitively; re-check title to skip rvizcam terminals.
                for wid in reversed(lines):
                    try:
                        title = subprocess.check_output(
                            ["xdotool", "getwindowname", wid],
                            text=True,
                            env=env,
                            stderr=subprocess.DEVNULL,
                        )
                        if "RViz" in title:
                            return wid
                    except (subprocess.SubprocessError, OSError):
                        continue
            except (subprocess.SubprocessError, OSError):
                pass

    return None


def switch_workspace(ws: int | str | None) -> str | None:
    if ws is None or not (_is_hyprland() and _has_cmd("hypruse")):
        return None
    prev_ws: str | None = None
    try:
        out = subprocess.check_output(["hypruse", "desktop"], text=True, stderr=subprocess.DEVNULL)
        for line in out.splitlines():
            if "focused" in line and "ws " in line:
                m = re.search(r"ws (\d+)", line)
                if m:
                    prev_ws = m.group(1)
                    break
        subprocess.run(
            ["hypruse", "hypr", "workspace", str(ws)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
    except (subprocess.SubprocessError, OSError):
        return None
    return prev_ws


def restore_workspace(prev_ws: str | None) -> None:
    if not prev_ws or not (_is_hyprland() and _has_cmd("hypruse")):
        return
    subprocess.run(
        ["hypruse", "hypr", "workspace", str(prev_ws)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )


def _crop_rviz_panels(raw_path: Path, out_path: Path) -> None:
    """Crop RViz2's top toolbar and left/right dock panels to keep the 3D viewport clean."""
    try:
        from PIL import Image

        with Image.open(raw_path) as im:
            w, h = im.size
            if w > 500 and h > 300:
                im.crop((int(w * 0.19), 58, int(w * 0.84), h - 26)).save(out_path)
            else:
                im.save(out_path)
        if raw_path != out_path and raw_path.exists():
            raw_path.unlink()
    except (OSError, ValueError):
        if raw_path != out_path and raw_path.exists():
            os.replace(raw_path, out_path)


def capture_hypruse(
    out_path: Path,
    ws: str | int | None = None,
    crop_panels: bool = True,
) -> tuple[bool, str | None]:
    if not (_is_hyprland() and _has_cmd("hypruse")):
        return False, None
    win = find_rviz_window(ws) or find_rviz_window()
    if not win:
        return False, None

    out_path.parent.mkdir(parents=True, exist_ok=True)
    raw = out_path.with_suffix(".raw.png") if crop_panels else out_path
    try:
        subprocess.run(
            ["hypruse", "screenshot", "--window", win, "--out", str(raw)],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    except (subprocess.SubprocessError, OSError):
        return False, win

    if crop_panels:
        _crop_rviz_panels(raw, out_path)
    return (out_path.is_file() and out_path.stat().st_size > 0), win


def capture_grim(out_path: Path, crop_panels: bool = True) -> bool:
    if not (_is_wayland() and _has_cmd("grim")):
        return False

    out_path.parent.mkdir(parents=True, exist_ok=True)
    raw = out_path.with_suffix(".raw.png") if crop_panels else out_path
    geom: str | None = None

    client = _find_hypr_client()
    if client:
        at = client.get("at") or [0, 0]
        sz = client.get("size") or [0, 0]
        if sz[0] > 0 and sz[1] > 0:
            geom = f"{at[0]},{at[1]} {sz[0]}x{sz[1]}"

    cmd = ["grim", "-g", geom, str(raw)] if geom else ["grim", str(raw)]
    try:
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except (subprocess.SubprocessError, OSError):
        return False

    if crop_panels and geom:
        _crop_rviz_panels(raw, out_path)
    elif raw != out_path and raw.exists():
        os.replace(raw, out_path)
    return out_path.is_file() and out_path.stat().st_size > 0


def capture_scrot(
    out_path: Path,
    crop_panels: bool = True,
    display: str | None = None,
) -> bool:
    if not (_is_x11(display) and _has_cmd("scrot")):
        return False

    env = os.environ.copy()
    if display:
        env["DISPLAY"] = display
    out_path.parent.mkdir(parents=True, exist_ok=True)
    raw = out_path.with_suffix(".raw.png") if crop_panels else out_path
    focused = False

    if _has_cmd("xdotool"):
        win = find_rviz_window(display=display)
        if win:
            try:
                subprocess.run(
                    ["xdotool", "windowactivate", "--sync", win],
                    check=True,
                    env=env,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                time.sleep(0.15)
                focused = True
            except (subprocess.SubprocessError, OSError):
                focused = False

    cmd = ["scrot", "-u", "-o", str(raw)] if focused else ["scrot", "-o", str(raw)]
    try:
        subprocess.run(
            cmd, check=True, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
    except (subprocess.SubprocessError, OSError):
        return False

    if crop_panels and focused:
        _crop_rviz_panels(raw, out_path)
    elif raw != out_path and raw.exists():
        os.replace(raw, out_path)
    return out_path.is_file() and out_path.stat().st_size > 0


def capture_import(
    out_path: Path,
    crop_panels: bool = True,
    display: str | None = None,
) -> bool:
    if not (_is_x11(display) and _has_cmd("import")):
        return False
    env = os.environ.copy()
    if display:
        env["DISPLAY"] = display
    out_path.parent.mkdir(parents=True, exist_ok=True)
    raw = out_path.with_suffix(".raw.png") if crop_panels else out_path
    win = find_rviz_window(display=display)
    try:
        subprocess.run(
            ["import", "-window", win or "root", str(raw)],
            check=True,
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    except (subprocess.SubprocessError, OSError):
        return False

    if crop_panels and win:
        _crop_rviz_panels(raw, out_path)
    elif raw != out_path and raw.exists():
        os.replace(raw, out_path)
    return out_path.is_file() and out_path.stat().st_size > 0


def candidate_backends(requested: str = "auto", display: str | None = None) -> list[str]:
    if requested != "auto":
        if requested not in VALID_BACKENDS:
            raise ValueError(
                f"Unknown backend '{requested}'. Choose from: {', '.join(VALID_BACKENDS)}"
            )
        return [requested]

    order: list[str] = []
    if not display and _is_hyprland() and _has_cmd("hypruse"):
        order.append("hypruse")
    if not display and _is_wayland() and _has_cmd("grim"):
        order.append("grim")
    if _is_x11(display) and _has_cmd("scrot"):
        order.append("scrot")
    if _is_x11(display) and _has_cmd("import"):
        order.append("import")
    return order


def capture_screenshot(
    out_path: str | Path,
    backend: str = "auto",
    ws: str | int | None = None,
    crop_panels: bool = True,
    display: str | None = None,
) -> tuple[str, str, str | None]:
    target = Path(out_path)
    tried: list[str] = []

    for name in candidate_backends(backend, display=display):
        tried.append(name)
        if name == "hypruse":
            ok, win = capture_hypruse(target, ws=ws, crop_panels=crop_panels)
            if ok:
                return str(target), "hypruse", win
        elif name == "grim" and capture_grim(target, crop_panels=crop_panels):
            return str(target), "grim", None
        elif name == "scrot" and capture_scrot(target, crop_panels=crop_panels, display=display):
            return str(target), "scrot", None
        elif name == "import" and capture_import(target, crop_panels=crop_panels, display=display):
            return str(target), "import", None

    raise RuntimeError(
        f"rvizcam: failed to capture screenshot (tried: {', '.join(tried) or 'none'}). "
        "Ensure RViz2 is open and install hypruse, grim, scrot, or ImageMagick import."
    )
