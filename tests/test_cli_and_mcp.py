"""Unit tests for rvizcam CLI, backends, visual diff/turntable, and MCP server."""

from __future__ import annotations

import json
from pathlib import Path
from unittest.mock import patch

from PIL import Image

from rvizcam.backends import candidate_backends
from rvizcam.cli import main as cli_main
from rvizcam.mcp_server import handle_request
from rvizcam.session import save_state
from rvizcam.visual import render_diff, stitch_turntable

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_candidate_backends_x11(monkeypatch):
    monkeypatch.delenv("HYPRLAND_INSTANCE_SIGNATURE", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    monkeypatch.setenv("DISPLAY", ":0")
    with patch("rvizcam.backends.shutil.which", side_effect=lambda c: f"/usr/bin/{c}" if c in ("scrot", "import") else None):
        assert candidate_backends("auto") == ["scrot", "import"]


def test_cli_list_and_orbit(tmp_path: Path, monkeypatch, capsys):
    monkeypatch.setenv("RVIZCAM_CACHE_DIR", str(tmp_path / "cache"))
    rc = cli_main(["list", str(REPO_ROOT / "examples" / "demo.rviz")])
    assert rc == 0
    out = capsys.readouterr().out
    assert "Fixed Frame: map" in out
    assert "LiDAR" in out

    save_state({"rviz": str(REPO_ROOT / "examples" / "demo.rviz")})
    idx = 0

    def fake_apply(*args, **kwargs):
        nonlocal idx
        p = tmp_path / f"tile_{idx}.png"
        idx += 1
        Image.new("RGB", (320, 210), color=(40 * idx, 80, 120)).save(p)
        return str(p)

    sheet = tmp_path / "orbit.png"
    with patch("rvizcam.cli.apply_view_and_capture", side_effect=fake_apply) as mock_apply:
        rc2 = cli_main(["orbit", "--frame", "base_link", "--out", str(sheet)])
    assert rc2 == 0
    assert mock_apply.call_count == 4
    with Image.open(sheet) as im:
        assert im.size == (1280, 840)


def test_diff_turntable_and_mcp(tmp_path: Path):
    a = tmp_path / "a.png"
    b = tmp_path / "b.png"
    Image.new("RGB", (100, 80), color=(40, 40, 40)).save(a)
    Image.new("RGB", (100, 80), color=(140, 40, 40)).save(b)
    metrics = render_diff(a, b, tmp_path / "diff.png")
    assert metrics["changed_pct"] == 100.0

    gif = tmp_path / "spin.gif"
    stitch_turntable([a, b], gif, fps=6, width=100)
    assert gif.is_file()

    init = handle_request({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
    assert init is not None and init["result"]["serverInfo"]["name"] == "rvizcam-mcp"

    called = handle_request(
        {
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": {
                "name": "rvizcheck_audit",
                "arguments": {"target": str(REPO_ROOT / "examples" / "demo.rviz")},
            },
        }
    )
    assert called is not None and called["result"]["isError"] is False
    data = json.loads(called["result"]["content"][0]["text"])
    assert data["issue_count"] == 0


def test_mcp_ping_parse_error_system_exit_and_return_image(tmp_path: Path, monkeypatch, capsys):
    import io

    from rvizcam.mcp_server import _run_cli_captured
    from rvizcam.mcp_server import main as mcp_main

    monkeypatch.setenv("RVIZCAM_CACHE_DIR", str(tmp_path / "cache"))

    ping = handle_request({"jsonrpc": "2.0", "id": 9, "method": "ping", "params": {}})
    assert ping == {"jsonrpc": "2.0", "id": 9, "result": {}}

    monkeypatch.setattr("sys.stdin", io.StringIO("{not json\n"))
    assert mcp_main([]) == 0
    err_resp = json.loads(capsys.readouterr().out.strip())
    assert err_resp["error"]["code"] == -32700

    rc, msg = _run_cli_captured(["list"])
    assert rc == 1 and "no active" in msg

    save_state({"rviz": str(REPO_ROOT / "examples" / "demo.rviz"), "launcher": ["box", "--"]})
    listed = handle_request(
        {"jsonrpc": "2.0", "id": 10, "method": "tools/call", "params": {"name": "rvizcam_list", "arguments": {}}}
    )
    assert listed is not None and listed["result"]["isError"] is False
    assert json.loads(listed["result"]["content"][0]["text"])["fixed_frame"] == "map"

    img_path = tmp_path / "shot.png"
    Image.new("RGB", (32, 32), color=(10, 20, 30)).save(img_path)
    with patch("rvizcam.cli.capture", return_value=str(img_path)):
        shot = handle_request(
            {
                "jsonrpc": "2.0",
                "id": 11,
                "method": "tools/call",
                "params": {"name": "rvizcam_shot", "arguments": {"return_image": True}},
            }
        )
    assert shot is not None and shot["result"]["isError"] is False
    assert shot["result"]["content"][1]["type"] == "image"
    assert shot["result"]["content"][1]["mimeType"] == "image/png"

    tools_resp = handle_request({"jsonrpc": "2.0", "id": 12, "method": "tools/list", "params": {}})
    names = {t["name"] for t in tools_resp["result"]["tools"]}
    assert {"rvizcam_look", "rvizcam_diff", "rvizcam_reload", "rvizcam_status"} <= names

    with patch("rvizcam.cli.open_session", return_value={"pid": 42}) as mock_open:
        assert cli_main(["reload", "--launcher", ""]) == 0
    assert mock_open.call_args.kwargs["launcher_override"] == []
