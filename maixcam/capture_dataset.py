"""Touchscreen dataset capture entry point (delegates to capture_standalone).

Run directly on MaixCAM before/during arena practice:
  python3 -m maixcam.capture_dataset
"""
from __future__ import annotations

from importlib.machinery import ModuleSpec
from pathlib import Path
import sys
import types

if not __package__:
    _pkg_dir = str(Path(__file__).resolve().parent)
    _pkg_name = "_maixcam_app"
    _pkg = sys.modules.get(_pkg_name)
    if _pkg is None or list(getattr(_pkg, "__path__", ())) != [_pkg_dir]:
        for _mod_name in [k for k in sys.modules if k == _pkg_name or k.startswith(f"{_pkg_name}.")]:
            del sys.modules[_mod_name]
        _pkg = types.ModuleType(_pkg_name)
        _pkg.__package__ = _pkg_name
        _pkg.__path__ = [_pkg_dir]
        _pkg.__spec__ = ModuleSpec(_pkg_name, loader=None, is_package=True)
        _pkg.__spec__.submodule_search_locations = [_pkg_dir]
        sys.modules[_pkg_name] = _pkg
    __package__ = _pkg_name

from .capture_standalone import (
    FAR_H,
    FAR_W,
    SAVE_BASE_DIR,
    run_capture as _run_standalone_capture,
)
from .config import RescueVisionConfig


def run_capture(
    output_dir: Path | None = None,
    width: int = 320,
    height: int = 224,
    auto_interval_s: float = 0.5,
) -> None:
    cfg_file = Path(__file__).resolve().parent / "config.json"
    if cfg_file.exists():
        cfg = RescueVisionConfig.load(cfg_file)
        width = cfg.frame_width
        height = cfg.frame_height

    _run_standalone_capture(
        base_dir=output_dir or SAVE_BASE_DIR,
        far_size=(max(FAR_W, width), max(FAR_H, height)),
        near_size=(width, height),
        auto_interval_s=auto_interval_s,
    )


if __name__ == "__main__":
    run_capture()
