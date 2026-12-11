#!/usr/bin/env python3
"""Gazebo & MAVLink telemetry node wrapping :class:`PilotGrader`.

Subscribes via ``gz.transport13`` to:
* ``/pilot_rov/odom``     (``gz.msgs.Odometry``)
* ``/pilot_rov/contacts`` (``gz.msgs.Contacts``)
* ``/rangefinder``        (``gz.msgs.LaserScan``)

Publishes:
* ``/training/status_json``      (``gz.msgs.StringMsg`` at 10 Hz)
* ``/pilot_rov/silt_emitter/cmd`` (``gz.msgs.ParticleEmitter`` on toggle / heartbeat)
* ``/training/status``           (optional ROS 2 ``std_msgs/msg/String`` JSON)
* MAVLink ``STATUSTEXT`` over UDP (``source_system=1, source_component=191``)

Saves an atomic JSON run report and appends ``summary.csv`` on completion or
clean ``SIGINT``/``SIGTERM`` exit once the run has reached ``ACTIVE``.
"""
from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any, Iterable, Optional

_PKG_ROOT = Path(__file__).resolve().parents[1]
if (_PKG_ROOT / "rov_sim_training").is_dir() and str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rov_sim_training.grader_core import PilotGrader  # noqa: E402
from rov_sim_training.training_config import SEDIMENT_MODES  # noqa: E402

ODOM_TOPIC = "/pilot_rov/odom"
CONTACTS_TOPIC = "/pilot_rov/contacts"
RANGEFINDER_TOPIC = "/rangefinder"
STATUS_JSON_TOPIC = "/training/status_json"
SILT_CMD_TOPIC = "/pilot_rov/silt_emitter/cmd"
ROS_STATUS_TOPIC = "/training/status"

SILT_EMITTER_NAME = "silt_emitter"
SILT_EMITTER_RATE = 20.0
SILT_EMITTER_LIFETIME = 5.0
RANGEFINDER_STALE_S = 1.0


# ----------------------------------------------------------------------
# Pure helper functions (importable without Gazebo / ROS runtime)
# ----------------------------------------------------------------------
def _parse_bool_arg(raw: str, default: Optional[bool]) -> Optional[bool]:
    text = str(raw).strip().lower()
    if text == "":
        return default
    if text in ("true", "1", "yes", "on"):
        return True
    if text in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"Expected boolean string (true/false), got {raw!r}")


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Convert quaternion (x, y, z, w) to planar yaw (radians)."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def extract_rangefinder_altitude(
    ranges: Iterable[float],
    range_min: float = 0.05,
    range_max: float = 50.0,
) -> Optional[float]:
    """Return minimum valid finite reading from a downward LaserScan."""
    lo = max(0.0, float(range_min))
    hi = float(range_max) if (math.isfinite(range_max) and range_max > lo) else 50.0
    valid = [
        float(r)
        for r in ranges
        if math.isfinite(r) and lo <= float(r) <= hi
    ]
    return min(valid) if valid else None


def _is_rov_or_tether_collider(name: str) -> bool:
    low = name.lower()
    return any(tok in low for tok in ("udin_rov", "rov_tether"))


def pick_contact_collider(name1: str, name2: str) -> Optional[str]:
    """Return the external obstacle collider from a Gazebo Contact pair."""
    n1 = (name1 or "").strip()
    n2 = (name2 or "").strip()
    if not n1 and not n2:
        return None
    rov1 = _is_rov_or_tether_collider(n1)
    rov2 = _is_rov_or_tether_collider(n2)
    if rov1 and not rov2:
        return n2 or None
    if rov2 and not rov1:
        return n1 or None
    if rov1 and rov2:
        return None
    return n1 or n2 or None


def wait_for_meta(
    meta_path: Path,
    timeout_s: float = 15.0,
    stop_event: Optional[threading.Event] = None,
) -> dict[str, Any]:
    """Wait up to ``timeout_s`` seconds for ``meta_path`` to exist and parse as JSON."""
    deadline = time.monotonic() + max(0.0, float(timeout_s))
    last_err: Optional[Exception] = None
    while True:
        if stop_event is not None and stop_event.is_set():
            raise InterruptedError("Interrupted while waiting for metadata file")
        if meta_path.is_file():
            try:
                data = json.loads(meta_path.read_text(encoding="utf-8"))
                if isinstance(data, dict):
                    return data
            except (OSError, json.JSONDecodeError) as exc:
                last_err = exc
        if time.monotonic() >= deadline:
            detail = f" ({last_err})" if last_err else ""
            raise TimeoutError(
                f"Timed out after {timeout_s:.1f}s waiting for meta file {meta_path}{detail}"
            )
        if stop_event is not None:
            stop_event.wait(0.1)
        else:
            time.sleep(0.1)


def _fmt_mmss(seconds: float) -> str:
    total = max(0, int(round(seconds)))
    return f"{total // 60:02d}:{total % 60:02d}"


def format_scorecard_line(st: dict[str, Any]) -> str:
    """Format a concise 1 Hz terminal status line from a status dict."""
    parts = [
        f"[{st['state']}]",
        f"LVL {st['level']} ({st['level_name']})",
        f"{_fmt_mmss(st['elapsed_s'])}/{_fmt_mmss(st['par_time_s'])}",
        f"SCORE {st['score']} ({st['grade']})",
        f"HITS {st['hits']}/{st['max_hits']}",
    ]
    if st["gates_total"] > 0:
        parts.append(f"GATES {st['gates_cleared']}/{st['gates_total']}")
        parts.append(f"CABLE {st['cable_err_m']:.2f}m")
    if st["level"] in (2, 3, 4):
        parts.append(f"ORBIT {st['orbit_pct']:.0f}%")
        parts.append(f"DIST {st['standoff_m']:.1f}m")
        parts.append(f"TURNS {st['net_turns']:+.2f}")
    if st.get("sediment_plume"):
        parts.append(f"SILT {st['silt_level']:.2f}")
    if st["warnings"]:
        parts.append("WARN:" + ",".join(st["warnings"]))
    return " | ".join(parts)


# ----------------------------------------------------------------------
# Optional telemetry sinks (MAVLink UDP & ROS 2 rclpy)
# ----------------------------------------------------------------------
class _MavlinkAlertSink:
    def __init__(self, host: str, port: int) -> None:
        self._conn = None
        if port <= 0:
            return
        try:
            from pymavlink import mavutil

            self._conn = mavutil.mavlink_connection(
                f"udpout:{host}:{port}",
                source_system=1,
                source_component=191,
            )
        except Exception as exc:
            print(f"[pilot_grader] MAVLink disabled ({exc})", file=sys.stderr, flush=True)

    def send(self, severity: int, text: str) -> None:
        if self._conn is None:
            return
        payload = text.encode("ascii", errors="replace")[:50]
        try:
            self._conn.mav.statustext_send(int(severity), payload)
        except Exception as exc:
            print(f"[pilot_grader] MAVLink send error: {exc}", file=sys.stderr, flush=True)

    def close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None


class _OptionalRosPublisher:
    def __init__(self, enabled: bool) -> None:
        self._rclpy = None
        self._node = None
        self._pub = None
        self._str_cls = None
        if not enabled:
            return
        try:
            import rclpy
            from std_msgs.msg import String as RosString

            if not rclpy.ok():
                rclpy.init(args=None)
            self._node = rclpy.create_node("pilot_grader")
            self._pub = self._node.create_publisher(RosString, ROS_STATUS_TOPIC, 10)
            self._rclpy = rclpy
            self._str_cls = RosString
        except Exception as exc:
            print(
                f"[pilot_grader] Optional ROS 2 publisher disabled ({exc})",
                file=sys.stderr,
                flush=True,
            )

    def publish(self, json_text: str) -> None:
        if self._pub is None or self._str_cls is None:
            return
        try:
            msg = self._str_cls()
            msg.data = json_text
            self._pub.publish(msg)
        except Exception:
            pass

    def close(self) -> None:
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
        if self._rclpy is not None:
            try:
                if self._rclpy.ok():
                    self._rclpy.shutdown()
            except Exception:
                pass
            self._rclpy = None


# ----------------------------------------------------------------------
# Live Gazebo node runner
# ----------------------------------------------------------------------
def _msg_stamp_sec(msg: Any, fallback: Optional[float] = None) -> float:
    try:
        if msg.HasField("header") and msg.header.HasField("stamp"):
            stamp = msg.header.stamp
            return float(stamp.sec) + float(stamp.nsec) * 1e-9
    except Exception:
        pass
    return fallback if fallback is not None else time.monotonic()


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Automated ROV pilot grader, sediment plume controller, and telemetry node."
    )
    p.add_argument("--meta-file", default="", help="Path to rov_train_l<N>_meta.json")
    p.add_argument(
        "--level",
        type=int,
        default=1,
        help="Level number fallback when --meta-file is omitted",
    )
    p.add_argument(
        "--meta-timeout",
        type=float,
        default=15.0,
        help="Seconds to wait for --meta-file to appear (default: 15.0)",
    )
    p.add_argument(
        "--grading",
        default="true",
        help="Enable grading state machine (true/false, default: true)",
    )
    p.add_argument(
        "--sediment-plume",
        default="",
        help="Override sediment plume enable (true/false; empty inherits meta)",
    )
    p.add_argument(
        "--sediment-mode",
        default="",
        help=f"Override sediment mode ({'/'.join(SEDIMENT_MODES)}; empty inherits meta)",
    )
    p.add_argument(
        "--qgc-mavlink-port",
        type=int,
        default=14550,
        help="UDP port for QGC MAVLink STATUSTEXT (0 disables; default: 14550)",
    )
    p.add_argument(
        "--qgc-host",
        default="127.0.0.1",
        help="Target host for QGC MAVLink STATUSTEXT (default: 127.0.0.1)",
    )
    p.add_argument(
        "--log-dir",
        default="",
        help="Run report directory (default: ~/.ros/pilot_training_runs)",
    )
    p.add_argument(
        "--status-hz",
        type=float,
        default=10.0,
        help="Publish rate for /training/status_json in Hz (default: 10.0)",
    )
    p.add_argument(
        "--no-ros",
        action="store_true",
        help="Disable optional rclpy /training/status publisher",
    )
    return p


def run_node(args: argparse.Namespace) -> int:
    stop_event = threading.Event()

    def _on_signal(_signum: int, _frame: Any) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    meta_path = (
        Path(args.meta_file)
        if args.meta_file
        else Path(f"/tmp/rov_train_l{args.level}_dir/rov_train_l{args.level}_meta.json")
    )
    try:
        meta = wait_for_meta(meta_path, timeout_s=args.meta_timeout, stop_event=stop_event)
    except InterruptedError:
        return 0
    except TimeoutError as exc:
        print(f"[pilot_grader] {exc}", file=sys.stderr, flush=True)
        return 1

    grading_enabled = bool(_parse_bool_arg(args.grading, True))
    plume_override = _parse_bool_arg(args.sediment_plume, None)
    mode_override = args.sediment_mode.strip().lower() or None
    log_dir = Path(args.log_dir).expanduser() if args.log_dir.strip() else None

    grader = PilotGrader(
        meta=meta,
        sediment_plume=plume_override,
        sediment_mode=mode_override,
        grading_enabled=grading_enabled,
        log_dir=log_dir,
    )

    import gz.transport13 as gzt
    from gz.msgs10 import (
        contacts_pb2,
        laserscan_pb2,
        odometry_pb2,
        particle_emitter_pb2,
        stringmsg_pb2,
    )

    mav_sink = _MavlinkAlertSink(args.qgc_host, int(args.qgc_mavlink_port))
    ros_pub = _OptionalRosPublisher(enabled=not args.no_ros)

    gz_node = gzt.Node()
    status_pub = gz_node.advertise(STATUS_JSON_TOPIC, stringmsg_pb2.StringMsg)
    silt_pub = (
        gz_node.advertise(SILT_CMD_TOPIC, particle_emitter_pb2.ParticleEmitter)
        if (grader.sediment_plume and grader.sediment_mode in ("hybrid", "3d"))
        else None
    )

    lock = threading.Lock()
    state_box: dict[str, Any] = {
        "altitude": None,
        "alt_wall_t": 0.0,
        "last_sim_t": None,
        "finished_saved": False,
        "last_emit_3d": None,
        "last_silt_pub_wall": 0.0,
    }

    def _publish_silt_cmd(emitting: bool) -> None:
        if silt_pub is None:
            return
        cmd = particle_emitter_pb2.ParticleEmitter()
        cmd.name = SILT_EMITTER_NAME
        cmd.emitting.data = bool(emitting)
        cmd.rate.data = SILT_EMITTER_RATE
        cmd.lifetime.data = SILT_EMITTER_LIFETIME
        silt_pub.publish(cmd)
        state_box["last_emit_3d"] = bool(emitting)
        state_box["last_silt_pub_wall"] = time.monotonic()

    def _dispatch_alerts(alerts: list[tuple[int, str]]) -> None:
        for sev, text in alerts:
            mav_sink.send(sev, text)

    def _maybe_save_on_finish(st: dict[str, Any]) -> None:
        if st["state"] in ("PASSED", "FAILED") and not state_box["finished_saved"]:
            state_box["finished_saved"] = True
            saved = grader.finalize_and_save()
            print(f"\n[pilot_grader] === {st['banner']} ===", flush=True)
            if saved is not None:
                print(f"[pilot_grader] Saved report: {saved}", flush=True)

    def _on_rangefinder(msg: Any) -> None:
        alt = extract_rangefinder_altitude(
            msg.ranges,
            range_min=getattr(msg, "range_min", 0.05),
            range_max=getattr(msg, "range_max", 50.0),
        )
        with lock:
            state_box["altitude"] = alt
            state_box["alt_wall_t"] = time.monotonic()

    def _on_odom(msg: Any) -> None:
        pos = msg.pose.position
        ori = msg.pose.orientation
        lin = msg.twist.linear
        yaw = quat_to_yaw(ori.x, ori.y, ori.z, ori.w)
        now_wall = time.monotonic()
        with lock:
            t_sec = _msg_stamp_sec(msg, fallback=state_box["last_sim_t"])
            state_box["last_sim_t"] = t_sec
            alt = (
                state_box["altitude"]
                if (now_wall - state_box["alt_wall_t"]) <= RANGEFINDER_STALE_S
                else None
            )
            st, alerts = grader.step(
                t_sec, pos.x, pos.y, pos.z, yaw, lin.x, lin.y, lin.z, alt
            )
            emit_now = bool(st["emit_3d"])
            need_silt_pub = (
                silt_pub is not None
                and (
                    state_box["last_emit_3d"] is None
                    or emit_now != state_box["last_emit_3d"]
                    or (emit_now and (now_wall - state_box["last_silt_pub_wall"]) >= 1.0)
                )
            )
            if need_silt_pub:
                _publish_silt_cmd(emit_now)
            _maybe_save_on_finish(st)
        _dispatch_alerts(alerts)

    def _on_contacts(msg: Any) -> None:
        all_alerts: list[tuple[int, str]] = []
        with lock:
            t_sec = _msg_stamp_sec(msg, fallback=state_box["last_sim_t"])
            for c in msg.contact:
                other = pick_contact_collider(c.collision1.name, c.collision2.name)
                if other is not None:
                    all_alerts.extend(grader.record_contact(t_sec, other))
            st = grader.status_dict()
            if silt_pub is not None and bool(st["emit_3d"]) != state_box["last_emit_3d"]:
                _publish_silt_cmd(bool(st["emit_3d"]))
            _maybe_save_on_finish(st)
        _dispatch_alerts(all_alerts)

    gz_node.subscribe(odometry_pb2.Odometry, ODOM_TOPIC, _on_odom)
    gz_node.subscribe(contacts_pb2.Contacts, CONTACTS_TOPIC, _on_contacts)
    gz_node.subscribe(laserscan_pb2.LaserScan, RANGEFINDER_TOPIC, _on_rangefinder)

    print(
        f"[pilot_grader] Started LVL {grader.level} ({grader.level_name}, scale={grader.scale}) "
        f"grading={grader.grading_enabled} plume={grader.sediment_plume}/{grader.sediment_mode} "
        f"meta={meta_path}",
        flush=True,
    )

    period_s = 1.0 / max(1.0, float(args.status_hz))
    last_print_wall = 0.0

    try:
        while not stop_event.is_set():
            loop_start = time.monotonic()
            with lock:
                st = grader.status_dict()
            payload = json.dumps(st, separators=(",", ":"))

            gz_msg = stringmsg_pb2.StringMsg()
            gz_msg.data = payload
            status_pub.publish(gz_msg)
            ros_pub.publish(payload)

            if (loop_start - last_print_wall) >= 1.0:
                last_print_wall = loop_start
                print(format_scorecard_line(st), flush=True)

            sleep_s = period_s - (time.monotonic() - loop_start)
            if sleep_s > 0.0:
                stop_event.wait(sleep_s)
    finally:
        with lock:
            if silt_pub is not None:
                try:
                    _publish_silt_cmd(False)
                except Exception:
                    pass
            st_final = grader.status_dict()
            saved = grader.finalize_and_save(reason="interrupted")
        print(f"[pilot_grader] Final: {format_scorecard_line(st_final)}", flush=True)
        if saved is not None and not state_box["finished_saved"]:
            print(f"[pilot_grader] Saved report: {saved}", flush=True)
        mav_sink.close()
        ros_pub.close()

    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_arg_parser()
    args, _unknown = parser.parse_known_args(argv)
    return run_node(args)


if __name__ == "__main__":
    raise SystemExit(main())
