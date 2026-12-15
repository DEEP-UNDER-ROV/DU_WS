#!/usr/bin/env python3
"""Synchronous Gazebo Harmonic launcher for the ROV pilot-training environment.

Generates ``/tmp/rov_train_l<N>_dir`` (world SDF, rendered ``udin_rov_pilot``
model, and atomic ``_meta.json``) before ``os.execvp``-ing ``gz sim`` with the
requested GUI mode and dynamically resolved ``GZ_SIM_*`` / ``GZ_CONFIG_PATH``
environment variables.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path
from typing import Optional

_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

_PKG_ROOT = _SCRIPT_DIR.parent
if (_PKG_ROOT / "rov_sim_training").is_dir() and str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from generate_training_world import generate_world_bundle  # noqa: E402
from rov_sim_training.training_config import (  # noqa: E402
    TrainingConfig,
    resolve_training_config,
)


def _normalize_sediment_plume(raw: str) -> str:
    text = str(raw).strip()
    if text.lower() == "auto":
        return ""
    return text


def _prepend_env_paths(env: dict[str, str], key: str, entries: list[str]) -> None:
    """Prepend non-empty unique entries to a colon-separated env var."""
    existing = [p for p in env.get(key, "").split(os.pathsep) if p]
    merged: list[str] = []
    seen: set[str] = set()
    for item in [*entries, *existing]:
        if item and item not in seen:
            merged.append(item)
            seen.add(item)
    if merged:
        env[key] = os.pathsep.join(merged)


def _append_env_path_if_missing(env: dict[str, str], key: str, entry: str) -> None:
    """Preserve existing env var while ensuring ``entry`` is present."""
    existing = [p for p in env.get(key, "").split(os.pathsep) if p]
    if entry and entry not in existing:
        existing.append(entry)
    if existing:
        env[key] = os.pathsep.join(existing)


def resolve_package_paths() -> tuple[Path, Path, Optional[Path]]:
    """Dynamically locate ``rov_sim`` share/prefix and ``ardupilot_gazebo`` prefix."""
    rov_sim_share: Optional[Path] = None
    rov_sim_prefix: Optional[Path] = None
    ardu_gazebo_prefix: Optional[Path] = None

    try:
        from ament_index_python.packages import (
            PackageNotFoundError,
            get_package_prefix,
            get_package_share_directory,
        )

        try:
            rov_sim_share = Path(get_package_share_directory("rov_sim")).resolve()
            rov_sim_prefix = Path(get_package_prefix("rov_sim")).resolve()
        except PackageNotFoundError:
            pass

        try:
            ardu_gazebo_prefix = Path(get_package_prefix("ardupilot_gazebo")).resolve()
        except PackageNotFoundError:
            pass
    except ImportError:
        pass

    if rov_sim_share is None:
        # Source-tree fallback: scripts/ -> rov_sim/
        if (_PKG_ROOT / "models").is_dir():
            rov_sim_share = _PKG_ROOT
        else:
            # Installed lib/<pkg>/ fallback -> share/<pkg>/
            cand_share = _SCRIPT_DIR.parents[1] / "share" / "rov_sim"
            if (cand_share / "models").is_dir():
                rov_sim_share = cand_share
    if rov_sim_share is None:
        raise FileNotFoundError(
            "Unable to locate rov_sim share directory (source install/setup.bash first)"
        )

    if rov_sim_prefix is None:
        if (_SCRIPT_DIR.parents[1] / "lib").is_dir():
            rov_sim_prefix = _SCRIPT_DIR.parents[1].resolve()
        else:
            rov_sim_prefix = _PKG_ROOT

    if ardu_gazebo_prefix is None:
        # Colcon isolated install sibling fallback
        sibling = rov_sim_prefix.parent / "ardupilot_gazebo"
        if (sibling / "lib" / "ardupilot_gazebo").is_dir():
            ardu_gazebo_prefix = sibling.resolve()

    return rov_sim_share, rov_sim_prefix, ardu_gazebo_prefix


def build_gz_env(
    base_env: dict[str, str],
    out_dir: Path,
    rov_sim_share: Path,
    rov_sim_prefix: Path,
    ardu_gazebo_prefix: Optional[Path],
) -> dict[str, str]:
    """Build environment dict for ``gz sim`` without clobbering existing paths."""
    env = dict(base_env)
    _prepend_env_paths(
        env,
        "GZ_SIM_RESOURCE_PATH",
        [str(out_dir.resolve()), str((rov_sim_share / "models").resolve())],
    )

    plugin_paths: list[str] = [
        str((rov_sim_prefix / "lib" / "rov_sim").resolve()),
        str((rov_sim_prefix / "lib").resolve()),
    ]
    if ardu_gazebo_prefix is not None:
        plugin_paths.append(
            str((ardu_gazebo_prefix / "lib" / "ardupilot_gazebo").resolve())
        )
    _prepend_env_paths(env, "GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_paths)

    if Path("/usr/share/gz").is_dir():
        _append_env_path_if_missing(env, "GZ_CONFIG_PATH", "/usr/share/gz")

    return env


def build_gz_command(
    cfg: TrainingConfig,
    world_path: Path,
    rov_sim_share: Path,
) -> list[str]:
    """Return the ``gz sim`` argv for ``cfg.gui_mode``."""
    if cfg.gui_mode == "fpv_chase":
        gui_cfg = (rov_sim_share / "config" / "pilot_gui.config").resolve()
        if not gui_cfg.is_file():
            raise FileNotFoundError(f"Missing GUI config: {gui_cfg}")
        return ["gz", "sim", "-v4", "-r", "--gui-config", str(gui_cfg), str(world_path)]
    if cfg.gui_mode == "chase":
        return ["gz", "sim", "-v4", "-r", str(world_path)]
    if cfg.gui_mode == "headless":
        return ["gz", "sim", "-s", "-v4", "-r", str(world_path)]
    raise ValueError(f"Unsupported gui_mode: {cfg.gui_mode!r}")


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Generate a pilot-training world bundle and exec Gazebo Harmonic."
    )
    p.add_argument("--level", default="1")
    p.add_argument("--scale", default="mini")
    p.add_argument("--visibility", default="")
    p.add_argument("--current-speed", default="")
    p.add_argument("--current-dir", default="")
    p.add_argument("--current-gust", default="")
    p.add_argument("--use-tether", default="")
    p.add_argument("--tether-links", default="30")
    p.add_argument("--tether-mode", default="")
    p.add_argument("--tether-length", default="")
    p.add_argument("--tether-seg-len", default="")
    p.add_argument(
        "--sediment-plume",
        default="auto",
        help="Enable sediment plume (auto|true|false; auto=false in L1, true in L2-L4)",
    )
    p.add_argument("--sediment-mode", default="hybrid")
    p.add_argument("--depth-fog", default="false")
    p.add_argument("--gui-mode", default="fpv_chase")
    p.add_argument("--ship-model", default="local")
    p.add_argument("--terrain", default="auto")
    p.add_argument("--terrain-intensity", default="auto")
    p.add_argument(
        "--out-dir",
        default="",
        help="Output bundle directory (default: /tmp/rov_train_l<level>_dir)",
    )
    p.add_argument(
        "--dry-run",
        action="store_true",
        help="Generate world bundle and print resolved gz command without execing",
    )
    return p


def _unlink_stale_meta(out_dir: Path, level: int) -> None:
    """Remove any stale _meta.json (and .json.tmp) before regenerating."""
    meta_path = out_dir / f"rov_train_l{level}_meta.json"
    for stale in (meta_path, meta_path.with_suffix(".json.tmp")):
        try:
            stale.unlink(missing_ok=True)
        except OSError:
            pass


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_arg_parser()
    args, _unknown = parser.parse_known_args(argv)

    # Remove any stale _meta.json as early as possible (before resolve_training_config)
    # so a concurrently launched pilot_grader.py never reads metadata from a prior run.
    early_level: Optional[int] = None
    try:
        parsed_lvl = int(str(args.level).strip())
        if parsed_lvl > 0:
            early_level = parsed_lvl
    except ValueError:
        early_level = None
    if early_level is not None:
        early_out_dir = (
            Path(args.out_dir).expanduser()
            if args.out_dir.strip()
            else Path(f"/tmp/rov_train_l{early_level}_dir")
        )
        _unlink_stale_meta(early_out_dir, early_level)

    try:
        cfg = resolve_training_config(
            level=args.level,
            scale=args.scale,
            visibility=args.visibility,
            current_speed=args.current_speed,
            current_dir=args.current_dir,
            current_gust=args.current_gust,
            use_tether=args.use_tether,
            tether_links=args.tether_links,
            tether_mode=args.tether_mode,
            tether_length=args.tether_length,
            tether_seg_len=args.tether_seg_len,
            sediment_plume=_normalize_sediment_plume(args.sediment_plume),
            sediment_mode=args.sediment_mode,
            depth_fog=args.depth_fog,
            gui_mode=args.gui_mode,
            ship_model=args.ship_model,
            terrain=args.terrain,
            terrain_intensity=args.terrain_intensity,
        )
    except ValueError as exc:
        print(f"[pilot_gz_runner] error: {exc}", file=sys.stderr, flush=True)
        return 2

    out_dir = (
        Path(args.out_dir).expanduser()
        if args.out_dir.strip()
        else Path(f"/tmp/rov_train_l{cfg.level}_dir")
    )
    if cfg.level != early_level:
        _unlink_stale_meta(out_dir, cfg.level)

    try:
        rov_sim_share, rov_sim_prefix, ardu_gazebo_prefix = resolve_package_paths()
        if ardu_gazebo_prefix is None:
            print(
                "[pilot_gz_runner] warning: ardupilot_gazebo package prefix not found; "
                "relying on existing GZ_SIM_SYSTEM_PLUGIN_PATH",
                file=sys.stderr,
                flush=True,
            )
        paths = generate_world_bundle(cfg, out_dir, rov_sim_share / "models")
        cmd = build_gz_command(cfg, paths["world"], rov_sim_share)
    except (ValueError, FileNotFoundError) as exc:
        print(f"[pilot_gz_runner] error: {exc}", file=sys.stderr, flush=True)
        return 2

    env = build_gz_env(
        os.environ, out_dir, rov_sim_share, rov_sim_prefix, ardu_gazebo_prefix
    )

    print(
        f"[pilot_gz_runner] LVL {cfg.level} ({cfg.level_name}, scale={cfg.scale}, "
        f"vis={cfg.visibility}, tether={cfg.use_tether}, "
        f"plume={cfg.sediment_plume}/{cfg.sediment_mode}, fog={cfg.depth_fog}, "
        f"gui={cfg.gui_mode}) -> {paths['world']}",
        flush=True,
    )

    if args.dry_run:
        print(f"[pilot_gz_runner] GZ_SIM_RESOURCE_PATH={env.get('GZ_SIM_RESOURCE_PATH', '')}")
        print(
            f"[pilot_gz_runner] GZ_SIM_SYSTEM_PLUGIN_PATH={env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
        )
        print(f"[pilot_gz_runner] GZ_CONFIG_PATH={env.get('GZ_CONFIG_PATH', '')}")
        print(f"[pilot_gz_runner] CMD={' '.join(cmd)}", flush=True)
        return 0

    os.environ.update(env)
    os.execvp(cmd[0], cmd)
    return 0  # unreachable


if __name__ == "__main__":
    raise SystemExit(main())
