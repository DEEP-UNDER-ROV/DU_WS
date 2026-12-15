#!/usr/bin/env python3
"""Unified Gazebo -> QGC RTP H.264 FPV video bridge.

Subscribes via ``gz.transport13`` to:
* ``/fpv/image``           (``gz.msgs10.image_pb2.Image``, ``RGB_INT8``, 640x360)
* ``/fpv/depth_image``     (``gz.msgs10.image_pb2.Image``, ``R_FLOAT32``, only when ``--depth-fog`` is enabled)
* ``/training/status_json`` (``gz.msgs10.stringmsg_pb2.StringMsg`` JSON from ``pilot_grader.py``)

Applies optional Beer-Lambert spectral depth fog, 2D sediment brownout, and
OpenCV margin scoring HUD via :mod:`rov_sim_training.video_effects` (with a
zero-copy bypass path when all effects are disabled), then streams H.264 RTP
over UDP to QGroundControl using universal software ``x264enc``.
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

_PKG_ROOT = Path(__file__).resolve().parents[1]
if (_PKG_ROOT / "rov_sim_training").is_dir() and str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rov_sim_training.training_config import (  # noqa: E402
    LEVEL_PRESETS,
    SEDIMENT_MODES,
    VISIBILITY_PRESETS,
)
from rov_sim_training.video_effects import process_fpv_frame  # noqa: E402

IMAGE_TOPIC = "/fpv/image"
DEPTH_TOPIC = "/fpv/depth_image"
STATUS_JSON_TOPIC = "/training/status_json"

# gz.msgs10.image_pb2.PixelFormatType values (duplicated so decoders stay pure)
_FMT_UNKNOWN = 0
_FMT_L_INT8 = 1
_FMT_RGB_INT8 = 3
_FMT_RGBA_INT8 = 4
_FMT_BGRA_INT8 = 5
_FMT_BGR_INT8 = 8
_FMT_R_FLOAT16 = 11
_FMT_R_FLOAT32 = 13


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


def build_gst_pipeline_str(
    port: int,
    host: str = "127.0.0.1",
    width: int = 640,
    height: int = 360,
    fps: int = 20,
    bitrate: int = 1500,
    key_int_max: int = 20,
) -> str:
    """Return the universal software x264enc -> rtph264pay -> udpsink pipeline string."""
    w = max(2, int(width))
    h = max(2, int(height))
    rate = max(1, int(fps))
    br = max(100, int(bitrate))
    keyint = max(1, int(key_int_max))
    p = int(port)
    return (
        f"appsrc name=fpv_src is-live=true block=false format=time "
        f"caps=video/x-raw,format=RGB,width={w},height={h},framerate={rate}/1 "
        f"! videoconvert "
        f"! x264enc tune=zerolatency speed-preset=ultrafast bitrate={br} key-int-max={keyint} "
        f"! video/x-h264,profile=baseline "
        f"! rtph264pay pt=96 config-interval=1 "
        f"! udpsink host={host} port={p} sync=false"
    )


def decode_gz_rgb_image(msg: Any) -> Optional[np.ndarray]:
    """Decode a Gazebo ``Image`` message into a ``(H, W, 3)`` ``uint8`` RGB array."""
    w = int(getattr(msg, "width", 0))
    h = int(getattr(msg, "height", 0))
    data = getattr(msg, "data", b"")
    if w <= 0 or h <= 0 or not data:
        return None

    fmt = int(getattr(msg, "pixel_format_type", _FMT_RGB_INT8))
    if fmt in (_FMT_RGB_INT8, _FMT_BGR_INT8, _FMT_UNKNOWN):
        channels = 3
    elif fmt in (_FMT_RGBA_INT8, _FMT_BGRA_INT8):
        channels = 4
    elif fmt == _FMT_L_INT8:
        channels = 1
    else:
        return None

    row_bytes = w * channels
    step = int(getattr(msg, "step", 0)) or row_bytes
    if step < row_bytes or len(data) < h * step:
        return None

    buf = np.frombuffer(data, dtype=np.uint8, count=h * step)
    if step == row_bytes:
        arr = buf.reshape(h, w, channels)
    else:
        arr = np.ascontiguousarray(
            buf.reshape(h, step)[:, :row_bytes].reshape(h, w, channels)
        )

    if fmt in (_FMT_RGB_INT8, _FMT_UNKNOWN):
        return arr
    if fmt == _FMT_BGR_INT8:
        return np.ascontiguousarray(arr[:, :, ::-1])
    if fmt == _FMT_RGBA_INT8:
        return np.ascontiguousarray(arr[:, :, :3])
    if fmt == _FMT_BGRA_INT8:
        return np.ascontiguousarray(arr[:, :, 2::-1])
    if fmt == _FMT_L_INT8:
        return np.repeat(arr, 3, axis=2)
    return None


def decode_gz_depth_image(msg: Any) -> Optional[np.ndarray]:
    """Decode a Gazebo ``R_FLOAT32`` (or ``R_FLOAT16``) depth ``Image`` to ``(H, W)`` ``float32``."""
    w = int(getattr(msg, "width", 0))
    h = int(getattr(msg, "height", 0))
    data = getattr(msg, "data", b"")
    if w <= 0 or h <= 0 or not data:
        return None

    fmt = int(getattr(msg, "pixel_format_type", _FMT_R_FLOAT32))
    if fmt in (_FMT_R_FLOAT32, _FMT_UNKNOWN):
        dtype = np.dtype("<f4")
        elem_bytes = 4
    elif fmt == _FMT_R_FLOAT16:
        dtype = np.dtype("<f2")
        elem_bytes = 2
    else:
        return None

    row_bytes = w * elem_bytes
    step = int(getattr(msg, "step", 0)) or row_bytes
    if step < row_bytes or len(data) < h * step:
        return None

    if step == row_bytes:
        depth = np.frombuffer(data, dtype=dtype, count=h * w).reshape(h, w)
    else:
        raw_u8 = np.frombuffer(data, dtype=np.uint8, count=h * step).reshape(h, step)
        packed = np.ascontiguousarray(raw_u8[:, :row_bytes])
        depth = packed.view(dtype).reshape(h, w)

    if dtype != np.float32:
        return depth.astype(np.float32)
    return depth


class GStreamerRtpH264Streamer:
    """PyGObject GStreamer wrapper pushing RGB frames over RTP H.264 UDP."""

    def __init__(
        self,
        port: int,
        host: str = "127.0.0.1",
        width: int = 640,
        height: int = 360,
        fps: int = 20,
        bitrate: int = 1500,
        key_int_max: int = 20,
    ) -> None:
        self.port = int(port)
        self.host = str(host)
        self.width = int(width)
        self.height = int(height)
        self.fps = max(1, int(fps))
        self.bitrate = int(bitrate)
        self.key_int_max = int(key_int_max)
        self.pipeline_str = build_gst_pipeline_str(
            port=self.port,
            host=self.host,
            width=self.width,
            height=self.height,
            fps=self.fps,
            bitrate=self.bitrate,
            key_int_max=self.key_int_max,
        )
        self._gst: Any = None
        self._pipeline: Any = None
        self._appsrc: Any = None
        self._frame_count: int = 0
        self._duration_ns: int = 0
        self._started: bool = False

    def start(self) -> None:
        if self._started:
            return
        import gi

        gi.require_version("Gst", "1.0")
        from gi.repository import Gst

        Gst.init(None)
        self._gst = Gst
        self._duration_ns = int(Gst.SECOND // self.fps)

        pipeline = Gst.parse_launch(self.pipeline_str)
        if pipeline is None:
            raise RuntimeError(f"Failed to construct GStreamer pipeline: {self.pipeline_str}")
        appsrc = pipeline.get_by_name("fpv_src")
        if appsrc is None:
            raise RuntimeError("GStreamer pipeline is missing appsrc named 'fpv_src'")

        ret = pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            bus = pipeline.get_bus()
            detail = ""
            if bus is not None:
                err_msg = bus.pop_filtered(Gst.MessageType.ERROR)
                if err_msg is not None:
                    err, dbg = err_msg.parse_error()
                    detail = f": {err} ({dbg})"
            pipeline.set_state(Gst.State.NULL)
            raise RuntimeError(f"GStreamer pipeline failed to enter PLAYING state{detail}")

        self._pipeline = pipeline
        self._appsrc = appsrc
        self._frame_count = 0
        self._started = True

    def push_frame(self, rgb: np.ndarray) -> bool:
        if not self._started or self._appsrc is None or self._gst is None:
            raise RuntimeError("GStreamerRtpH264Streamer.start() must be called before push_frame()")

        frame = rgb
        if frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError(f"Expected (H, W, 3) RGB frame, got shape {frame.shape}")
        if frame.shape[0] != self.height or frame.shape[1] != self.width:
            frame = cv2.resize(
                frame, (self.width, self.height), interpolation=cv2.INTER_AREA
            )
        if frame.dtype != np.uint8:
            frame = np.clip(frame, 0, 255).astype(np.uint8)
        if not frame.flags["C_CONTIGUOUS"]:
            frame = np.ascontiguousarray(frame)

        data = frame.tobytes()
        Gst = self._gst
        buf = Gst.Buffer.new_allocate(None, len(data), None)
        buf.fill(0, data)
        pts = self._frame_count * self._duration_ns
        buf.pts = pts
        buf.dts = pts
        buf.duration = self._duration_ns
        self._frame_count += 1

        flow = self._appsrc.emit("push-buffer", buf)
        return bool(flow == Gst.FlowReturn.OK)

    def stop(self) -> None:
        if not self._started:
            return
        try:
            if self._appsrc is not None:
                self._appsrc.emit("end-of-stream")
        except Exception:
            pass
        try:
            if self._pipeline is not None and self._gst is not None:
                self._pipeline.set_state(self._gst.State.NULL)
        except Exception:
            pass
        self._pipeline = None
        self._appsrc = None
        self._started = False


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Gazebo FPV -> QGC RTP H.264 video bridge with fog, brownout, and HUD."
    )
    parser.add_argument(
        "--qgc-video-port",
        type=int,
        default=5600,
        help="Destination UDP port for QGC RTP H.264 stream (default: 5600)",
    )
    parser.add_argument(
        "--qgc-host",
        default="127.0.0.1",
        help="Destination host for QGC RTP H.264 stream (default: 127.0.0.1)",
    )
    parser.add_argument(
        "--visibility",
        default="",
        help="Visibility preset (clear|murky|heavy); empty inherits from --level or /training/status_json",
    )
    parser.add_argument(
        "--level",
        type=int,
        default=None,
        help="Optional training level (1-4) used when --visibility is empty",
    )
    parser.add_argument(
        "--scale",
        default="mini",
        help="World scale (mini|big) for far_clip selection (default: mini)",
    )
    parser.add_argument(
        "--far-clip",
        type=float,
        default=None,
        help="Optional explicit Beer-Lambert far clip distance in meters",
    )
    parser.add_argument(
        "--depth-fog",
        nargs="?",
        const="true",
        default="false",
        help="Enable Beer-Lambert depth fog using /fpv/depth_image (true|false, default: false)",
    )
    parser.add_argument(
        "--hud-overlay",
        nargs="?",
        const="true",
        default="true",
        help="Enable OpenCV scoring HUD overlay (true|false, default: true)",
    )
    parser.add_argument(
        "--sediment-mode",
        default="hybrid",
        help="Sediment plume mode (hybrid|3d|2d, default: hybrid)",
    )
    parser.add_argument(
        "--sediment-plume",
        default="",
        help="Optional sediment plume override (true|false; empty defers to status_json)",
    )
    parser.add_argument("--image-topic", default=IMAGE_TOPIC)
    parser.add_argument("--depth-topic", default=DEPTH_TOPIC)
    parser.add_argument("--status-topic", default=STATUS_JSON_TOPIC)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--bitrate", type=int, default=1500)
    return parser


def resolve_bridge_config(args: argparse.Namespace) -> dict[str, Any]:
    """Convert parsed CLI arguments into a ``process_fpv_frame`` config dictionary."""
    depth_fog = bool(_parse_bool_arg(args.depth_fog, False))
    hud_overlay = bool(_parse_bool_arg(args.hud_overlay, True))
    sediment_plume = _parse_bool_arg(args.sediment_plume, None)

    sediment_mode = str(args.sediment_mode or "hybrid").strip().lower()
    if sediment_mode not in SEDIMENT_MODES:
        raise ValueError(
            f"Unsupported --sediment-mode {args.sediment_mode!r}; expected one of {SEDIMENT_MODES}"
        )

    scale = str(args.scale or "mini").strip().lower()
    if scale not in ("mini", "big"):
        scale = "mini"

    vis = str(args.visibility or "").strip().lower()
    if not vis and args.level in LEVEL_PRESETS:
        vis = str(LEVEL_PRESETS[args.level]["visibility"])
    if vis and vis not in VISIBILITY_PRESETS:
        raise ValueError(
            f"Unsupported --visibility {args.visibility!r}; expected one of {tuple(VISIBILITY_PRESETS)}"
        )

    far_clip: Optional[float] = None
    if args.far_clip is not None:
        far_clip = float(args.far_clip)
    elif vis:
        preset = VISIBILITY_PRESETS[vis]
        far_clip = float(
            preset["far_clip_big"] if scale == "big" else preset["far_clip"]
        )

    return {
        "visibility": vis,
        "scale": scale,
        "far_clip": far_clip,
        "depth_fog": depth_fog,
        "hud_overlay": hud_overlay,
        "sediment_mode": sediment_mode,
        "sediment_plume": sediment_plume,
    }


def run_bridge(args: argparse.Namespace) -> int:
    cfg = resolve_bridge_config(args)

    stop_event = threading.Event()
    frame_event = threading.Event()

    def _handle_sig(_signum: int, _frame: Any) -> None:
        stop_event.set()
        frame_event.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    import gz.transport13 as gzt
    from gz.msgs10 import image_pb2, stringmsg_pb2

    streamer = GStreamerRtpH264Streamer(
        port=int(args.qgc_video_port),
        host=str(args.qgc_host),
        width=int(args.width),
        height=int(args.height),
        fps=int(args.fps),
        bitrate=int(args.bitrate),
    )

    lock = threading.Lock()
    state: dict[str, Any] = {
        "rgb": None,
        "rgb_seq": 0,
        "depth": None,
        "status": None,
    }

    def _on_image(msg: Any) -> None:
        arr = decode_gz_rgb_image(msg)
        if arr is None:
            return
        with lock:
            state["rgb"] = arr
            state["rgb_seq"] += 1
        frame_event.set()

    def _on_depth(msg: Any) -> None:
        depth = decode_gz_depth_image(msg)
        if depth is None:
            return
        with lock:
            state["depth"] = depth

    def _on_status(msg: Any) -> None:
        raw = getattr(msg, "data", "")
        if not raw:
            return
        try:
            parsed = json.loads(raw)
        except (TypeError, json.JSONDecodeError):
            return
        if isinstance(parsed, dict):
            with lock:
                state["status"] = parsed

    gz_node = gzt.Node()
    gz_node.subscribe(image_pb2.Image, args.image_topic, _on_image)
    gz_node.subscribe(stringmsg_pb2.StringMsg, args.status_topic, _on_status)
    if cfg["depth_fog"]:
        gz_node.subscribe(image_pb2.Image, args.depth_topic, _on_depth)

    streamer.start()
    print(
        f"[fpv_video_bridge] Streaming {args.width}x{args.height}@{args.fps}Hz "
        f"-> udp://{args.qgc_host}:{args.qgc_video_port} "
        f"(vis={cfg['visibility'] or 'auto'}, scale={cfg['scale']}, "
        f"depth_fog={cfg['depth_fog']}, hud_overlay={cfg['hud_overlay']}, "
        f"sediment_mode={cfg['sediment_mode']})",
        flush=True,
    )

    last_seq = 0
    pushed = 0
    try:
        while not stop_event.is_set():
            if not frame_event.wait(timeout=0.5):
                continue
            frame_event.clear()
            if stop_event.is_set():
                break

            with lock:
                seq = state["rgb_seq"]
                if seq == last_seq or state["rgb"] is None:
                    continue
                rgb = state["rgb"]
                depth = state["depth"] if cfg["depth_fog"] else None
                status = dict(state["status"]) if state["status"] is not None else None
                last_seq = seq

            processed = process_fpv_frame(rgb, depth, status, cfg)
            streamer.push_frame(processed)
            pushed += 1
            if pushed == 1:
                print(
                    f"[fpv_video_bridge] First frame encoded ({processed.shape[1]}x{processed.shape[0]})",
                    flush=True,
                )
    finally:
        streamer.stop()
        print(f"[fpv_video_bridge] Stopped after {pushed} frames.", flush=True)

    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_arg_parser()
    args, _unknown = parser.parse_known_args(argv)
    return run_bridge(args)


if __name__ == "__main__":
    raise SystemExit(main())
