"""Unit & GStreamer pipeline tests for Task 5 (video_effects & fpv_video_bridge)."""
from __future__ import annotations

import importlib.util
import socket
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from rov_sim_training.training_config import VISIBILITY_PRESETS  # noqa: E402
from rov_sim_training.video_effects import (  # noqa: E402
    BROWNOUT_RGB,
    apply_beer_lambert_fog,
    apply_sediment_brownout,
    draw_scoring_hud,
    process_fpv_frame,
)


def _load_bridge_module():
    script_path = PKG_ROOT / "scripts" / "fpv_video_bridge.py"
    spec = importlib.util.spec_from_file_location("fpv_video_bridge", script_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_beer_lambert_nonfinite_depth_and_spectral_attenuation():
    """Review Focus #5: non-finite/<=0 depth clamps to far_clip and R attenuates > B."""
    preset = VISIBILITY_PRESETS["murky"]
    beta_rgb = preset["beta_rgb"]
    bg_rgb = preset["bg_rgb"]
    far_clip = preset["far_clip"]

    # Synthetic 64x64 image: top half pure white (255, 255, 255), bottom half bright red (240, 40, 40)
    rgb = np.zeros((64, 64, 3), dtype=np.uint8)
    rgb[:32, :, :] = (255, 255, 255)
    rgb[32:, :, :] = (240, 40, 40)

    # Distinct depth bands covering 1.0 m, 5.0 m, NaN, +inf, -inf, 0.0, and explicit far_clip
    depth = np.full((64, 64), far_clip, dtype=np.float32)
    depth[:, 0:10] = 1.0
    depth[:, 10:20] = 5.0
    depth[:, 20:30] = np.nan
    depth[:, 30:40] = np.inf
    depth[:, 40:48] = -np.inf
    depth[:, 48:56] = 0.0
    depth[:, 56:64] = far_clip

    out = apply_beer_lambert_fog(rgb, depth, beta_rgb, bg_rgb, far_clip)

    assert out.dtype == np.uint8
    assert out.shape == (64, 64, 3)
    assert np.all(np.isfinite(out))

    # NaN, +inf, -inf, and 0.0 must clamp identically to far_clip attenuation (not 0 or NaN)
    ref_far = out[:, 56:64]
    np.testing.assert_array_equal(out[:, 20:28], ref_far)
    np.testing.assert_array_equal(out[:, 30:38], ref_far)
    np.testing.assert_array_equal(out[:, 40:48], ref_far)
    np.testing.assert_array_equal(out[:, 48:56], ref_far)

    # Verify analytical Beer-Lambert value at far_clip on white pixel (non-zero, near bg_rgb)
    expected_far = np.rint(
        255.0 * np.exp(-np.array(beta_rgb) * far_clip)
        + np.array(bg_rgb) * (1.0 - np.exp(-np.array(beta_rgb) * far_clip))
    ).astype(np.uint8)
    np.testing.assert_allclose(out[0, 22], expected_far, atol=1)
    assert int(out[0, 22].sum()) > 0

    # At 5.0 m on white pixels, red attenuates more strongly than green, which attenuates more than blue
    px_5m = out[10, 15]
    assert px_5m[0] < px_5m[1] < px_5m[2]
    # And 5.0 m attenuates more strongly than 1.0 m across all channels on white pixels
    px_1m = out[10, 5]
    assert np.all(px_5m < px_1m)

    # On bright red pixels at 5.0 m, red drops sharply while blue rises toward bg_rgb[2]
    red_1m = out[48, 5]
    red_5m = out[48, 15]
    assert int(red_5m[0]) < int(red_1m[0])


def test_sediment_brownout_scales_with_silt():
    """silt_level=0.0 is unchanged; silt_level=0.9 shifts toward (110,95,65) and blurs HF detail."""
    # High-frequency checkerboard pattern with cool cyan/blue colors far from muddy brown
    yy, xx = np.indices((128, 128))
    checker = ((yy // 2 + xx // 2) % 2).astype(np.uint8)
    rgb = np.empty((128, 128, 3), dtype=np.uint8)
    rgb[checker == 0] = (20, 40, 220)
    rgb[checker == 1] = (220, 240, 255)

    unchanged = apply_sediment_brownout(rgb, 0.0)
    assert unchanged.dtype == np.uint8
    assert unchanged.shape == rgb.shape
    np.testing.assert_array_equal(unchanged, rgb)

    heavy = apply_sediment_brownout(rgb, 0.9)
    assert heavy.dtype == np.uint8
    assert heavy.shape == rgb.shape

    brown = np.array(BROWNOUT_RGB, dtype=np.float32)
    assert tuple(BROWNOUT_RGB) == (110, 95, 65)

    dist_orig = float(np.linalg.norm(rgb.mean(axis=(0, 1)) - brown))
    dist_heavy = float(np.linalg.norm(heavy.mean(axis=(0, 1)) - brown))
    assert dist_heavy < dist_orig * 0.45

    # High-frequency spatial gradient variance must drop significantly due to blur + haze
    hf_orig = float(np.var(np.diff(rgb.astype(np.float32), axis=1)))
    hf_heavy = float(np.var(np.diff(heavy.astype(np.float32), axis=1)))
    assert hf_heavy < hf_orig * 0.15


def test_hud_renders_with_missing_and_active_status():
    """Review Focus #5: HUD handles None & active status, preserves center ROI, and bypasses cleanly."""
    base = np.full((360, 640, 3), (25, 60, 85), dtype=np.uint8)
    flags = {
        "visibility": "murky",
        "depth_fog": False,
        "sediment_mode": "hybrid",
    }

    # Missing status (before /training/status_json arrives) must render without exception
    out_none = draw_scoring_hud(base, None, flags)
    assert out_none.dtype == np.uint8
    assert out_none.shape == base.shape
    assert not np.array_equal(out_none[:55, :, :], base[:55, :, :])

    # Center ROI stays untouched for both None and ACTIVE status
    center_y0, center_y1 = 90, 270
    center_x0, center_x1 = 100, 540
    np.testing.assert_array_equal(
        out_none[center_y0:center_y1, center_x0:center_x1],
        base[center_y0:center_y1, center_x0:center_x1],
    )

    active_status = {
        "state": "ACTIVE",
        "score": 88,
        "grade": "B",
        "hits": 1,
        "max_hits": 5,
        "gates_cleared": 2,
        "gates_total": 4,
        "cable_err_m": 0.42,
        "orbit_pct": 50.0,
        "standoff_m": 3.1,
        "net_turns": 0.35,
        "silt_level": 0.15,
        "emit_3d": True,
        "warnings": ["TETHER WRAP"],
        "banner": "",
        "level": 3,
        "level_name": "wreck_rocks",
        "elapsed_s": 64.5,
        "par_time_s": 180.0,
        "current_speed": 0.25,
        "current_dir": 90.0,
        "visibility": "murky",
    }
    out_active = draw_scoring_hud(base, active_status, flags)
    assert out_active.dtype == np.uint8
    assert out_active.shape == base.shape
    # Visible HUD pixels in both top and bottom margins
    assert not np.array_equal(out_active[:55, :, :], base[:55, :, :])
    assert not np.array_equal(out_active[305:, :, :], base[305:, :, :])
    # Center ROI remains completely unobstructed
    np.testing.assert_array_equal(
        out_active[center_y0:center_y1, center_x0:center_x1],
        base[center_y0:center_y1, center_x0:center_x1],
    )
    # Original buffer was not mutated in place
    assert int(base[0, 0, 0]) == 25

    # Completion banner renders cleanly in upper band on PASSED / FAILED
    passed_status = dict(active_status, state="PASSED", score=94, grade="A", banner="PASS - GRADE A (94)")
    out_pass = draw_scoring_hud(base, passed_status, flags)
    assert not np.array_equal(out_pass[50:90, 120:520], base[50:90, 120:520])

    # Bypass path: depth_fog=False, hud_overlay=False, silt_level <= 0.02 returns exact same array
    bypass = process_fpv_frame(
        base,
        None,
        {"silt_level": 0.0},
        {
            "depth_fog": False,
            "hud_overlay": False,
            "visibility": "clear",
            "sediment_mode": "hybrid",
        },
    )
    assert bypass is base


def test_gstreamer_x264_udp_pipeline_emits_packets():
    """Exact x264enc -> rtph264pay -> udpsink pipeline emits >= 1 RTP UDP packet on localhost."""
    bridge = _load_bridge_module()

    # Bind an ephemeral UDP socket on 127.0.0.1 to receive RTP packets
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
        sock.settimeout(3.0)

        pipeline_desc = bridge.build_gst_pipeline_str(
            port=port, host="127.0.0.1", width=640, height=360, fps=20, bitrate=1500
        )
        assert "x264enc" in pipeline_desc
        assert "tune=zerolatency" in pipeline_desc
        assert "speed-preset=ultrafast" in pipeline_desc
        assert "profile=baseline" in pipeline_desc
        assert "rtph264pay" in pipeline_desc
        assert "pt=96" in pipeline_desc
        assert "config-interval=1" in pipeline_desc
        assert f"port={port}" in pipeline_desc

        streamer = bridge.GStreamerRtpH264Streamer(
            port=port, host="127.0.0.1", width=640, height=360, fps=20, bitrate=1500
        )
        try:
            streamer.start()
            for i in range(10):
                frame = np.zeros((360, 640, 3), dtype=np.uint8)
                frame[:, :, 0] = (i * 25) % 256
                frame[:, :, 1] = 120
                frame[:, :, 2] = 200
                # Moving bright bar so x264 emits non-trivial NAL units
                x0 = (i * 40) % 560
                frame[80:280, x0 : x0 + 60] = (255, 255, 255)
                ok = streamer.push_frame(frame)
                assert ok is True
                time.sleep(0.01)

            packets = []
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and len(packets) < 3:
                try:
                    data, _addr = sock.recvfrom(65535)
                    if data:
                        packets.append(data)
                except socket.timeout:
                    break
        finally:
            streamer.stop()

        assert len(packets) >= 1
        # Verify RTP v2 header (version bits 6..7 == 2) and payload type 96
        first = packets[0]
        assert len(first) >= 12
        assert (first[0] >> 6) == 2
        assert (first[1] & 0x7F) == 96
    finally:
        sock.close()


def test_fpv_bridge_cli_and_gz_image_decoders():
    """CLI tolerates ROS 2 --ros-args, resolves heavy/big far_clip, and decodes gz images."""
    bridge = _load_bridge_module()

    parser = bridge.build_arg_parser()
    args, unknown = parser.parse_known_args(
        [
            "--qgc-video-port",
            "5610",
            "--visibility",
            "heavy",
            "--scale",
            "big",
            "--depth-fog",
            "true",
            "--hud-overlay",
            "false",
            "--sediment-mode",
            "3d",
            "--ros-args",
            "-r",
            "__node:=fpv_video_bridge",
        ]
    )
    assert args.qgc_video_port == 5610
    assert "--ros-args" in unknown

    cfg = bridge.resolve_bridge_config(args)
    assert cfg["depth_fog"] is True
    assert cfg["hud_overlay"] is False
    assert cfg["visibility"] == "heavy"
    assert cfg["far_clip"] == pytest.approx(VISIBILITY_PRESETS["heavy"]["far_clip_big"])
    assert cfg["sediment_mode"] == "3d"

    # sediment_mode='3d' bypasses 2D brownout even when silt_level is high
    img = np.full((64, 64, 3), (30, 80, 120), dtype=np.uint8)
    out_3d = process_fpv_frame(img, None, {"silt_level": 0.95}, cfg)
    assert out_3d is img

    # Decode RGB_INT8 (format=3) with padded row stride
    raw_rgb = np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3)
    padded_rows = np.concatenate([raw_rgb.reshape(4, 18), np.zeros((4, 2), dtype=np.uint8)], axis=1)
    rgb_msg = SimpleNamespace(
        width=6,
        height=4,
        step=20,
        pixel_format_type=3,
        data=padded_rows.tobytes(),
    )
    decoded_rgb = bridge.decode_gz_rgb_image(rgb_msg)
    assert decoded_rgb is not None
    assert decoded_rgb.shape == (4, 6, 3)
    np.testing.assert_array_equal(decoded_rgb, raw_rgb)

    # Decode R_FLOAT32 (format=13) preserving NaN/inf for downstream fog sanitization
    raw_depth = np.array(
        [[1.0, 2.5, np.nan], [np.inf, 0.0, 4.2]], dtype=np.float32
    )
    depth_msg = SimpleNamespace(
        width=3,
        height=2,
        step=12,
        pixel_format_type=13,
        data=raw_depth.tobytes(),
    )
    decoded_depth = bridge.decode_gz_depth_image(depth_msg)
    assert decoded_depth is not None
    assert decoded_depth.shape == (2, 3)
    assert decoded_depth.dtype == np.float32
    assert np.isnan(decoded_depth[0, 2])
    assert np.isinf(decoded_depth[1, 0])
    assert decoded_depth[0, 1] == pytest.approx(2.5)


def test_hud_level4_return_to_start_cue():
    """Level 4 ACTIVE with gates cleared, full orbit, and |turns| <= 0.6 renders RETURN TO START."""
    base = np.full((360, 640, 3), (25, 60, 85), dtype=np.uint8)
    flags = {"visibility": "heavy", "depth_fog": True, "sediment_mode": "hybrid"}
    center_y0, center_y1 = 90, 270
    center_x0, center_x1 = 100, 540

    l4_ready_return = {
        "state": "ACTIVE",
        "score": 95,
        "grade": "A",
        "hits": 0,
        "max_hits": 5,
        "gates_cleared": 4,
        "gates_total": 4,
        "cable_err_m": 0.3,
        "orbit_pct": 100.0,
        "standoff_m": 3.0,
        "net_turns": 0.25,
        "silt_level": 0.12,
        "emit_3d": True,
        "warnings": ["SILT"],
        "banner": "",
        "level": 4,
        "level_name": "full_mission",
        "elapsed_s": 140.0,
        "par_time_s": 300.0,
        "current_speed": 0.35,
        "current_dir": 90.0,
        "visibility": "heavy",
    }
    out_cue = draw_scoring_hud(base, l4_ready_return, flags)
    # Info banner drawn in upper-center band (below top bar, above center ROI)
    assert not np.array_equal(out_cue[50:90, 180:460], base[50:90, 180:460])
    # Center FPV ROI remains completely unobstructed
    np.testing.assert_array_equal(
        out_cue[center_y0:center_y1, center_x0:center_x1],
        base[center_y0:center_y1, center_x0:center_x1],
    )

    # When tether is still wrapped (|net_turns| > 0.6), banner is NOT drawn
    l4_wrapped = dict(l4_ready_return, net_turns=0.95, warnings=["UNWIND TETHER"])
    out_wrapped = draw_scoring_hud(base, l4_wrapped, flags)
    np.testing.assert_array_equal(out_wrapped[50:90, 180:460], base[50:90, 180:460])

    # When orbit is incomplete, banner is NOT drawn
    l4_mid_orbit = dict(l4_ready_return, orbit_pct=87.5)
    out_mid = draw_scoring_hud(base, l4_mid_orbit, flags)
    np.testing.assert_array_equal(out_mid[50:90, 180:460], base[50:90, 180:460])

