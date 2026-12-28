"""Persistent RViz2 session management, view patching, and screenshot capture."""

from __future__ import annotations

import json
import os
import re
import select
import shutil
import signal
import subprocess
import time
from pathlib import Path
from typing import Any

from rvizcam.backends import (
    capture_screenshot,
    find_rviz_window,
    restore_workspace,
    switch_workspace,
)
from rvizcam.config import RvizcamConfig, get_shot_dir, get_state_file, resolve_target
from rvizcam.rviz_yaml import (
    apply_display_overrides,
    load_rviz_yaml,
    patch_orbit_view,
    patch_top_view,
    save_rviz_yaml,
)


def load_state(state_file: Path | None = None) -> dict[str, Any]:
    path = state_file or get_state_file()
    if path.is_file():
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
    return {}


def save_state(state: dict[str, Any], state_file: Path | None = None) -> None:
    path = state_file or get_state_file()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(state, indent=2) + "\n", encoding="utf-8")


def build_rviz_cmd(launcher: list[str] | None, rviz_file: str, *, headless: bool = False) -> list[str]:
    base = [*(launcher or []), "rviz2", "-d", rviz_file]
    if headless:
        if shutil.which("xvfb-run") is None:
            raise RuntimeError("rvizcam: --headless requires `xvfb-run` installed on the host.")
        return ["xvfb-run", "-a", "-s", "-screen 0 1280x800x24", *base]
    return base


def _start_xvfb(resolution: str = "1280x800x24", timeout: float = 5.0) -> tuple[subprocess.Popen[bytes], str]:
    if shutil.which("Xvfb") is None:
        raise RuntimeError("rvizcam: --headless requires `Xvfb` installed on the host.")
    r_fd, w_fd = os.pipe()
    proc: subprocess.Popen[bytes] | None = None
    try:
        proc = subprocess.Popen(
            ["Xvfb", "-displayfd", str(w_fd), "-screen", "0", resolution, "-nolisten", "tcp"],
            pass_fds=(w_fd,),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        os.close(w_fd)
        w_fd = -1
        buf = b""
        deadline = time.monotonic() + timeout
        while b"\n" not in buf and time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            ready, _, _ = select.select([r_fd], [], [], remaining)
            if not ready:
                break
            chunk = os.read(r_fd, 64)
            if not chunk:
                break
            buf += chunk
        disp_num = buf.decode("ascii", errors="ignore").strip().splitlines()
        if not disp_num or not disp_num[0].isdigit():
            raise RuntimeError("rvizcam: Xvfb failed to start and report a display.")
        return proc, f":{disp_num[0]}"
    except Exception:
        if proc is not None:
            close_pid(proc.pid)
        raise
    finally:
        if w_fd >= 0:
            os.close(w_fd)
        os.close(r_fd)


def is_pid_alive(pid: int | None) -> bool:
    if not pid or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def close_pid(pid: int | None) -> None:
    if not pid or not is_pid_alive(pid):
        return
    try:
        os.killpg(pid, signal.SIGTERM)
    except OSError:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            return
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if not is_pid_alive(pid):
            return
        time.sleep(0.2)
    try:
        os.killpg(pid, signal.SIGKILL)
    except OSError:
        pass


def open_session(
    target: str,
    cfg: RvizcamConfig,
    *,
    ws: int | None = None,
    launcher_override: list[str] | None = None,
    backend_override: str | None = None,
    cwd_override: str | None = None,
    timeout: float = 25.0,
    headless: bool = False,
    software_gl: bool = False,
    preserve_ws: bool = False,
    rviz_override: str | None = None,
) -> dict[str, Any]:
    """Start an RViz2 session for a .rviz config or named profile."""
    rviz_path, prof = resolve_target(target, cfg)
    active_rviz = rviz_override or rviz_path
    if not os.path.isfile(active_rviz):
        raise FileNotFoundError(f"rvizcam: .rviz file not found: {active_rviz}")

    prev_state = load_state()
    if headless:
        close_session(quiet=True)
        prev_ws: str | None = None
    elif preserve_ws:
        prev_ws = prev_state.get("prev_ws")
        close_session(quiet=True, restore_ws=False)
    else:
        close_session(quiet=True)
        prev_ws = switch_workspace(ws)

    launcher = (
        launcher_override
        if launcher_override is not None
        else (prof.launcher if (prof and prof.launcher) else cfg.launcher)
    )
    cwd = cwd_override or (prof.cwd if prof and prof.cwd else str(Path(rviz_path).parent))
    backend = backend_override or cfg.backend

    env = os.environ.copy()
    if prof and prof.env:
        env.update(prof.env)
    if software_gl:
        env["LIBGL_ALWAYS_SOFTWARE"] = "1"

    shot_dir = get_shot_dir()
    shot_dir.mkdir(parents=True, exist_ok=True)
    log_path = shot_dir / "session.log"

    xvfb_pid: int | None = None
    display: str | None = None
    win: str | None = None
    ready = False
    try:
        if headless:
            xvfb_proc, display = _start_xvfb()
            xvfb_pid = xvfb_proc.pid
            env["DISPLAY"] = display

        cmd = build_rviz_cmd(launcher, active_rviz, headless=False)
        with log_path.open("w", encoding="utf-8") as logf:
            proc = subprocess.Popen(
                cmd,
                env=env,
                cwd=cwd,
                stdout=logf,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError(
                    f"rvizcam: RViz2 exited early (code {proc.returncode}). See {log_path}"
                )
            win = (
                find_rviz_window(display=display)
                if headless
                else (find_rviz_window(ws) or find_rviz_window())
            )
            if win:
                time.sleep(max(1.5, cfg.settle_time))
                ready = True
                break
            time.sleep(0.5)

        if not ready:
            close_pid(proc.pid)
            raise TimeoutError(
                f"rvizcam: timed out after {timeout:.0f}s waiting for RViz2. See {log_path}"
            )
    except Exception:
        if xvfb_pid:
            close_pid(xvfb_pid)
        if prev_ws:
            restore_workspace(prev_ws)
        raise

    state: dict[str, Any] = {
        "target": target,
        "rviz": rviz_path,
        "active_rviz": active_rviz,
        "headless": headless,
        "software_gl": software_gl,
        "display": display,
        "xvfb_pid": xvfb_pid,
        "ws": str(ws) if (ws is not None and not headless) else None,
        "prev_ws": prev_ws,
        "launcher": launcher,
        "backend": backend,
        "cwd": cwd,
        "pid": proc.pid,
        "win": win,
        "log": str(log_path),
    }
    save_state(state)
    return state


def close_session(*, quiet: bool = False, restore_ws: bool = True) -> bool:
    st = load_state()
    pid = st.get("pid")
    closed = False
    if pid and is_pid_alive(pid):
        close_pid(int(pid))
        closed = True

    display = st.get("display")
    active_rviz = st.get("active_rviz") or st.get("rviz")
    if st.get("launcher") and find_rviz_window(st.get("ws"), display=display):
        pattern = f"rviz2.*{re.escape(str(active_rviz))}" if active_rviz else "rviz2"
        try:
            subprocess.run(
                [*st["launcher"], "pkill", "-f", pattern],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
                timeout=5.0,
            )
        except (subprocess.SubprocessError, OSError):
            pass
        time.sleep(0.6)
        closed = True

    xvfb_pid = st.get("xvfb_pid")
    if xvfb_pid and is_pid_alive(int(xvfb_pid)):
        close_pid(int(xvfb_pid))
        closed = True

    if restore_ws and st.get("prev_ws"):
        restore_workspace(str(st["prev_ws"]))
    if st:
        st["pid"] = None
        st["win"] = None
        st["xvfb_pid"] = None
        st["display"] = None
        save_state(st)
    return closed


def get_status() -> dict[str, Any]:
    st = load_state()
    pid = st.get("pid")
    display = st.get("display")
    win = find_rviz_window(st.get("ws"), display=display)
    if not win and not display:
        win = find_rviz_window()
    st["alive"] = bool(is_pid_alive(pid) or win)
    st["win"] = win
    return st


def apply_view_and_capture(
    state: dict[str, Any],
    cfg: RvizcamConfig,
    *,
    view_mode: str,
    view_params: dict[str, Any],
    out_path: str | None = None,
    backend_override: str | None = None,
    launcher_override: list[str] | None = None,
    crop_panels: bool = True,
    only: list[str] | None = None,
    hide: list[str] | None = None,
    fixed_frame: str | None = None,
    hide_panels: bool = False,
    ensure_marker_topic: str | None = None,
) -> str:
    """Patch the active .rviz YAML with a new camera view, reopen RViz2, and capture PNG."""
    base_rviz = state.get("rviz")
    if not base_rviz or not os.path.isfile(base_rviz):
        raise FileNotFoundError("rvizcam: no active .rviz session. Run 'rvizcam open <file.rviz>' first.")

    data = load_rviz_yaml(base_rviz)
    if view_mode == "orbit":
        patched = patch_orbit_view(data, **view_params)
    elif view_mode == "top":
        patched = patch_top_view(data, **view_params)
    elif view_mode == "keep":
        patched = data
    else:
        raise ValueError(f"rvizcam: unsupported view mode '{view_mode}'")

    if only or hide or fixed_frame or hide_panels or ensure_marker_topic:
        patched = apply_display_overrides(
            patched,
            only=only,
            hide=hide,
            fixed_frame=fixed_frame,
            hide_panels=hide_panels,
            ensure_marker_topic=ensure_marker_topic,
        )

    shot_dir = get_shot_dir()
    shot_dir.mkdir(parents=True, exist_ok=True)
    tmp_rviz = save_rviz_yaml(patched, shot_dir / "active_view.rviz")

    ws = int(state["ws"]) if state.get("ws") is not None else None
    launcher = launcher_override if launcher_override is not None else state.get("launcher")
    st2 = open_session(
        state.get("target") or base_rviz,
        cfg,
        ws=ws,
        launcher_override=launcher,
        backend_override=backend_override or state.get("backend"),
        cwd_override=state.get("cwd"),
        headless=bool(state.get("headless", False)),
        software_gl=bool(state.get("software_gl", False)),
        preserve_ws=True,
        rviz_override=str(tmp_rviz),
    )
    if view_mode != "keep":
        st2["last_view"] = {"mode": view_mode, "params": view_params}
    elif state.get("last_view"):
        st2["last_view"] = state["last_view"]
    save_state(st2)
    return capture(
        st2,
        out_path,
        backend_override=backend_override,
        crop_panels=crop_panels,
    )


def capture(
    state: dict[str, Any],
    out_path: str | None = None,
    *,
    backend_override: str | None = None,
    crop_panels: bool = True,
) -> str:
    shot_dir = get_shot_dir()
    shot_dir.mkdir(parents=True, exist_ok=True)
    dest = out_path or str(shot_dir / f"shot_{int(time.time() * 1000)}.png")
    backend = backend_override or state.get("backend") or "auto"

    path, used_backend, win = capture_screenshot(
        dest,
        backend=backend,
        ws=state.get("ws"),
        crop_panels=crop_panels,
        display=state.get("display"),
    )
    state["last_backend"] = used_backend
    if win:
        state["win"] = win
    save_state(state)
    return path
