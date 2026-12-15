#!/usr/bin/env python3
"""Live Gazebo water current publisher for ``gz-sim-hydrodynamics-system``.

Publishes ``gz.msgs.Vector3d`` on ``/ocean_current`` via ``gz.transport13`` at
a configurable rate (default 1 Hz). Supports optional smooth ``±15%`` current
gust modulation and tolerates ROS 2 ``--ros-args`` via ``parse_known_args()``.
"""
from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any, Optional

_PKG_ROOT = Path(__file__).resolve().parents[1]
if (_PKG_ROOT / "rov_sim_training").is_dir() and str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rov_sim_training.training_config import LEVEL_PRESETS  # noqa: E402

CURRENT_TOPIC = "/ocean_current"
DEFAULT_DIRECTION_DEG = 90.0
DEFAULT_RATE_HZ = 1.0

# Smooth two-harmonic gust parameters: |0.10*sin(...) + 0.05*sin(...)| <= 0.15
_GUST_AMP_PRIMARY = 0.10
_GUST_PERIOD_PRIMARY_S = 17.0
_GUST_AMP_SECONDARY = 0.05
_GUST_PERIOD_SECONDARY_S = 7.0


def _parse_bool_arg(raw: Any, default: Optional[bool]) -> Optional[bool]:
    if isinstance(raw, bool):
        return raw
    if raw is None:
        return default
    text = str(raw).strip().lower()
    if text == "":
        return default
    if text in ("true", "1", "yes", "on"):
        return True
    if text in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"Expected boolean string (true/false), got {raw!r}")


def _parse_optional_float(raw: Any, default: Optional[float]) -> Optional[float]:
    if raw is None:
        return default
    if isinstance(raw, (int, float)) and not isinstance(raw, bool):
        val = float(raw)
        if not math.isfinite(val):
            raise ValueError(f"Expected finite float, got {raw!r}")
        return val
    text = str(raw).strip()
    if text == "":
        return default
    val = float(text)
    if not math.isfinite(val):
        raise ValueError(f"Expected finite float, got {raw!r}")
    return val


def compute_current_vector(
    speed: float,
    direction_deg: float,
    elapsed_s: float,
    gust: bool,
) -> tuple[float, float, float]:
    """Compute world-frame water current velocity ``(vx, vy, vz)`` in m/s.

    Parameters
    ----------
    speed:
        Base current speed in m/s (negative values clamp to ``0.0``).
    direction_deg:
        Heading in degrees in the Gazebo world XY plane (``0`` = ``+X``,
        ``90`` = ``+Y``).
    elapsed_s:
        Elapsed seconds since publisher start (used when ``gust=True``).
    gust:
        When ``True``, smoothly modulates speed within ``±15%`` of ``speed``.
    """
    base_speed = float(speed)
    if not math.isfinite(base_speed) or base_speed <= 0.0:
        return (0.0, 0.0, 0.0)

    if gust:
        t = float(elapsed_s)
        factor = (
            1.0
            + _GUST_AMP_PRIMARY * math.sin(2.0 * math.pi * t / _GUST_PERIOD_PRIMARY_S)
            + _GUST_AMP_SECONDARY * math.sin(2.0 * math.pi * t / _GUST_PERIOD_SECONDARY_S)
        )
        eff_speed = base_speed * factor
    else:
        eff_speed = base_speed

    rad = math.radians(float(direction_deg))
    return (eff_speed * math.cos(rad), eff_speed * math.sin(rad), 0.0)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Publish live world-frame water current vectors (gz.msgs.Vector3d) "
            "on /ocean_current for Gazebo Harmonic Hydrodynamics."
        )
    )
    parser.add_argument(
        "--speed",
        default="",
        help="Base current speed in m/s (empty inherits from --level or 0.0)",
    )
    parser.add_argument(
        "--direction",
        default="",
        help=(
            "Current heading in degrees in world XY plane "
            "(0=+X, 90=+Y; default: 90.0)"
        ),
    )
    parser.add_argument(
        "--gust",
        nargs="?",
        const="true",
        default="",
        help=(
            "Enable smooth ±15%% current gusts "
            "(flag or true|false; empty inherits from --level or false)"
        ),
    )
    parser.add_argument(
        "--rate-hz",
        type=float,
        default=DEFAULT_RATE_HZ,
        help=f"Publish rate in Hz (default: {DEFAULT_RATE_HZ})",
    )
    parser.add_argument(
        "--topic",
        default=CURRENT_TOPIC,
        help=f"Gazebo transport topic name (default: {CURRENT_TOPIC})",
    )
    parser.add_argument(
        "--level",
        type=int,
        default=None,
        help="Optional training level (1-4) used when --speed or --gust is empty",
    )
    return parser


def resolve_current_config(args: argparse.Namespace) -> dict[str, Any]:
    """Validate and resolve parsed CLI arguments into runtime parameters."""
    preset = LEVEL_PRESETS.get(args.level) if args.level is not None else None
    default_speed = float(preset["current_speed"]) if preset is not None else 0.0
    default_gust = bool(preset["current_gust"]) if preset is not None else False

    speed = _parse_optional_float(args.speed, default_speed)
    assert speed is not None
    if speed < 0.0:
        raise ValueError(f"--speed must be >= 0.0, got {args.speed!r}")

    direction_deg = _parse_optional_float(args.direction, DEFAULT_DIRECTION_DEG)
    assert direction_deg is not None

    gust = bool(_parse_bool_arg(args.gust, default_gust))

    rate_hz = float(args.rate_hz)
    if not math.isfinite(rate_hz) or rate_hz <= 0.0:
        raise ValueError(f"--rate-hz must be > 0.0, got {args.rate_hz!r}")

    topic = str(args.topic or CURRENT_TOPIC).strip() or CURRENT_TOPIC

    return {
        "speed": speed,
        "direction_deg": direction_deg,
        "gust": gust,
        "rate_hz": rate_hz,
        "topic": topic,
    }


def run_publisher(args: argparse.Namespace) -> int:
    cfg = resolve_current_config(args)

    stop_event = threading.Event()

    def _handle_sig(_signum: int, _frame: Any) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    import gz.transport13 as gzt
    from gz.msgs10.vector3d_pb2 import Vector3d

    node = gzt.Node()
    pub = node.advertise(cfg["topic"], Vector3d)
    if not pub.valid():
        print(
            f"[ocean_current_pub] Failed to advertise {cfg['topic']}",
            file=sys.stderr,
            flush=True,
        )
        return 1

    period = 1.0 / cfg["rate_hz"]
    t0 = time.monotonic()
    published = 0

    print(
        f"[ocean_current_pub] Publishing on {cfg['topic']} at {cfg['rate_hz']:.2f} Hz "
        f"(speed={cfg['speed']:.3f} m/s, dir={cfg['direction_deg']:.1f} deg, "
        f"gust={cfg['gust']})",
        flush=True,
    )

    try:
        while not stop_event.is_set():
            elapsed = time.monotonic() - t0
            vx, vy, vz = compute_current_vector(
                cfg["speed"], cfg["direction_deg"], elapsed, cfg["gust"]
            )
            msg = Vector3d(x=vx, y=vy, z=vz)
            pub.publish(msg)
            published += 1
            if stop_event.wait(timeout=period):
                break
    finally:
        print(
            f"[ocean_current_pub] Stopped cleanly after {published} messages.",
            flush=True,
        )

    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_arg_parser()
    args, _unknown = parser.parse_known_args(argv)
    return run_publisher(args)


if __name__ == "__main__":
    raise SystemExit(main())
