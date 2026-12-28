"""Configuration and XDG path helpers for rvizcam and rvizcheck."""

from __future__ import annotations

import os
import re
import shlex
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib  # type: ignore[no-redef]


def get_config_path() -> Path:
    override = os.environ.get("RVIZCAM_CONFIG")
    if override:
        return Path(override).expanduser()
    xdg = os.environ.get("XDG_CONFIG_HOME")
    base = Path(xdg).expanduser() if xdg else Path.home() / ".config"
    return base / "rvizcam" / "config.toml"


def get_cache_dir() -> Path:
    override = os.environ.get("RVIZCAM_CACHE_DIR")
    if override:
        return Path(override).expanduser()
    xdg = os.environ.get("XDG_CACHE_HOME")
    base = Path(xdg).expanduser() if xdg else Path.home() / ".cache"
    return base / "rvizcam"


def get_state_file() -> Path:
    session = os.environ.get("RVIZCAM_SESSION", "").strip()
    if session:
        safe = re.sub(r"[^A-Za-z0-9._-]+", "_", session).strip("._-") or "default"
        return get_cache_dir() / "sessions" / f"{safe}.json"
    return get_cache_dir() / "state.json"


def get_shot_dir() -> Path:
    return get_cache_dir() / "shots"


@dataclass
class ProfileConfig:
    name: str
    rviz: str
    launcher: list[str] = field(default_factory=list)
    cwd: str | None = None
    env: dict[str, str] = field(default_factory=dict)


@dataclass
class RvizcamConfig:
    launcher: list[str] = field(default_factory=list)
    backend: str = "auto"
    crop_panels: bool = True
    settle_time: float = 1.5
    profiles: dict[str, ProfileConfig] = field(default_factory=dict)


def parse_cmd_value(value: str | list[str] | None) -> list[str]:
    if not value:
        return []
    if isinstance(value, str):
        return shlex.split(value)
    return [str(x) for x in value]


def load_config(path: Path | None = None) -> RvizcamConfig:
    cfg_path = path or get_config_path()
    cfg = RvizcamConfig()

    if cfg_path.is_file():
        with cfg_path.open("rb") as fh:
            raw: dict[str, Any] = tomllib.load(fh)
        cfg.launcher = parse_cmd_value(raw.get("launcher"))
        if "backend" in raw:
            cfg.backend = str(raw["backend"])
        if "crop_panels" in raw:
            cfg.crop_panels = bool(raw["crop_panels"])
        if "settle_time" in raw:
            cfg.settle_time = float(raw["settle_time"])

        for pname, pdata in (raw.get("profiles") or {}).items():
            if isinstance(pdata, str):
                cfg.profiles[pname] = ProfileConfig(
                    name=pname, rviz=os.path.expanduser(pdata)
                )
            elif isinstance(pdata, dict):
                rviz_val = os.path.expanduser(str(pdata.get("rviz", "")))
                cwd_val = pdata.get("cwd")
                cfg.profiles[pname] = ProfileConfig(
                    name=pname,
                    rviz=rviz_val,
                    launcher=parse_cmd_value(pdata.get("launcher")),
                    cwd=os.path.expanduser(str(cwd_val)) if cwd_val else None,
                    env={str(k): str(v) for k, v in (pdata.get("env") or {}).items()},
                )

    env_launcher = os.environ.get("RVIZCAM_LAUNCHER")
    if env_launcher:
        cfg.launcher = parse_cmd_value(env_launcher)

    env_backend = os.environ.get("RVIZCAM_BACKEND")
    if env_backend:
        cfg.backend = env_backend.strip()

    return cfg


def resolve_target(target: str, cfg: RvizcamConfig) -> tuple[str, ProfileConfig | None]:
    if target in cfg.profiles:
        prof = cfg.profiles[target]
        return os.path.abspath(os.path.expanduser(prof.rviz)), prof
    return os.path.abspath(os.path.expanduser(target)), None
