"""Regression tests for backends, session lifecycle, headless Xvfb, and ffmpeg concat."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path
from unittest.mock import MagicMock, patch

from PIL import Image

from rvizcam.backends import capture_import, find_rviz_window
from rvizcam.config import RvizcamConfig
from rvizcam.session import close_session, load_state, open_session, save_state
from rvizcam.visual import stitch_turntable


def test_find_rviz_window_prefers_class_and_skips_rvizcam(monkeypatch):
    monkeypatch.setenv("HYPRLAND_INSTANCE_SIGNATURE", "sig")
    monkeypatch.delenv("DISPLAY", raising=False)
    clients = [
        {"class": "kitty", "title": "rvizcam --help", "address": "0x1", "workspace": {"id": 1}},
        {"class": "rviz2", "title": "demo.rviz", "address": "0x2", "workspace": {"id": 2}},
    ]
    with (
        patch("rvizcam.backends.shutil.which", side_effect=lambda c: f"/usr/bin/{c}" if c == "hyprctl" else None),
        patch("rvizcam.backends.subprocess.check_output", return_value=json.dumps(clients)),
    ):
        assert find_rviz_window() == "0x2"


def test_find_rviz_window_x11_skips_lowercase_rvizcam(monkeypatch):
    monkeypatch.delenv("HYPRLAND_INSTANCE_SIGNATURE", raising=False)
    monkeypatch.setenv("DISPLAY", ":99")

    def fake_out(cmd, **kwargs):
        if cmd[:3] == ["xdotool", "search", "--class"]:
            return ""
        if cmd[:3] == ["xdotool", "search", "--name"]:
            return "101\n"
        if cmd[:2] == ["xdotool", "getwindowname"]:
            return "rvizcam terminal"
        return ""

    with (
        patch("rvizcam.backends.shutil.which", side_effect=lambda c: f"/usr/bin/{c}" if c == "xdotool" else None),
        patch("rvizcam.backends.subprocess.check_output", side_effect=fake_out),
    ):
        assert find_rviz_window(display=":99") is None


def test_capture_import_skips_crop_on_root_fallback(tmp_path: Path):
    out = tmp_path / "shot.png"

    def fake_run(cmd, **kwargs):
        assert cmd[2] == "root"
        Image.new("RGB", (800, 600), color=(5, 6, 7)).save(cmd[3])
        return subprocess.CompletedProcess(cmd, 0)

    with (
        patch("rvizcam.backends.shutil.which", side_effect=lambda c: f"/usr/bin/{c}" if c == "import" else None),
        patch("rvizcam.backends.find_rviz_window", return_value=None),
        patch("rvizcam.backends.subprocess.run", side_effect=fake_run),
    ):
        assert capture_import(out, crop_panels=True, display=":99") is True

    with Image.open(out) as im:
        assert im.size == (800, 600)


def test_open_session_restores_ws_on_early_exit_and_close_scopes_pkill(tmp_path: Path, monkeypatch):
    monkeypatch.setenv("RVIZCAM_CACHE_DIR", str(tmp_path / "cache"))
    rviz = tmp_path / "a.rviz"
    rviz.write_text("Visualization Manager: {}\n", encoding="utf-8")

    mock_proc = MagicMock()
    mock_proc.pid = 12345
    mock_proc.poll.return_value = 1
    mock_proc.returncode = 1

    with (
        patch("rvizcam.session.switch_workspace", return_value="1"),
        patch("rvizcam.session.restore_workspace") as mock_restore,
        patch("rvizcam.session.subprocess.Popen", return_value=mock_proc),
    ):
        try:
            open_session(str(rviz), RvizcamConfig(), ws=3)
            assert False, "expected RuntimeError"
        except RuntimeError:
            pass
    mock_restore.assert_called_once_with("1")

    save_state(
        {
            "pid": None,
            "rviz": str(rviz),
            "active_rviz": str(rviz),
            "launcher": ["box", "--"],
            "display": ":99",
            "xvfb_pid": 54321,
        }
    )
    with (
        patch("rvizcam.session.find_rviz_window", return_value="999"),
        patch("rvizcam.session.is_pid_alive", return_value=True),
        patch("rvizcam.session.close_pid") as mock_close_pid,
        patch("rvizcam.session.subprocess.run") as mock_run,
    ):
        assert close_session() is True
    pkill_cmd = mock_run.call_args[0][0]
    assert "rviz2.*" in pkill_cmd[-1]
    mock_close_pid.assert_called_once_with(54321)
    assert load_state()["xvfb_pid"] is None


def test_stitch_turntable_mp4_escapes_quotes_and_surfaces_stderr(tmp_path: Path):
    frame = tmp_path / "it's_frame.png"
    Image.new("RGB", (32, 32), color=(1, 2, 3)).save(frame)
    out = tmp_path / "out.mp4"
    captured_list = {}

    def fake_run(cmd, **kwargs):
        list_path = Path(cmd[cmd.index("-i") + 1])
        captured_list["text"] = list_path.read_text(encoding="utf-8")
        assert kwargs["timeout"] == 120.0
        return subprocess.CompletedProcess(cmd, 1, stdout="", stderr="boom ffmpeg")

    with (
        patch("rvizcam.visual.shutil.which", return_value="/usr/bin/ffmpeg"),
        patch("rvizcam.visual.subprocess.run", side_effect=fake_run),
    ):
        try:
            stitch_turntable([frame], out, fps=6, width=64)
            assert False, "expected RuntimeError"
        except RuntimeError as exc:
            assert "boom ffmpeg" in str(exc)

    assert "it'\\''s_frame.png" in captured_list["text"]


def test_open_session_headless_and_capture_forwards_display(tmp_path: Path, monkeypatch):
    from rvizcam.session import capture

    monkeypatch.setenv("RVIZCAM_CACHE_DIR", str(tmp_path / "cache"))
    rviz = tmp_path / "h.rviz"
    rviz.write_text("Visualization Manager: {}\n", encoding="utf-8")

    xvfb_proc = MagicMock(pid=22222)
    rviz_proc = MagicMock(pid=33333)
    rviz_proc.poll.return_value = None
    seen_env = {}

    def fake_popen(cmd, **kwargs):
        seen_env.update(kwargs["env"])
        return rviz_proc

    with (
        patch("rvizcam.session._start_xvfb", return_value=(xvfb_proc, ":77")),
        patch("rvizcam.session.subprocess.Popen", side_effect=fake_popen),
        patch("rvizcam.session.find_rviz_window", return_value="win77") as mock_find,
        patch("rvizcam.session.time.sleep"),
    ):
        st = open_session(str(rviz), RvizcamConfig(), headless=True, software_gl=True)

    assert seen_env["DISPLAY"] == ":77"
    assert seen_env["LIBGL_ALWAYS_SOFTWARE"] == "1"
    mock_find.assert_called_with(display=":77")
    assert st["display"] == ":77" and st["xvfb_pid"] == 22222

    with patch("rvizcam.session.capture_screenshot", return_value=(str(tmp_path / "o.png"), "import", None)) as mock_cap:
        capture(st, str(tmp_path / "o.png"))
    assert mock_cap.call_args.kwargs["display"] == ":77"

    # preserve_ws keeps prev_ws without switching/restoring workspaces
    save_state({"rviz": str(rviz), "prev_ws": "1", "ws": "2", "pid": None})
    with (
        patch("rvizcam.session.switch_workspace") as mock_sw,
        patch("rvizcam.session.restore_workspace") as mock_rw,
        patch("rvizcam.session.subprocess.Popen", return_value=rviz_proc),
        patch("rvizcam.session.find_rviz_window", return_value="win2"),
        patch("rvizcam.session.time.sleep"),
    ):
        st2 = open_session(str(rviz), RvizcamConfig(), ws=2, preserve_ws=True)
    mock_sw.assert_not_called()
    mock_rw.assert_not_called()
    assert st2["prev_ws"] == "1"
