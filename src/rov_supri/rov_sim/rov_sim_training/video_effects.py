"""Vectorized FPV video effects and OpenCV scoring HUD for QGC streaming.

Pure NumPy + OpenCV (no ROS or Gazebo imports) so unit tests and headless
pipelines can exercise Beer-Lambert underwater fog, 2D sediment brownout,
and margin HUD overlays deterministically.

All image arrays use ``RGB`` channel order (``uint8``, shape ``(H, W, 3)``),
matching Gazebo ``RGB_INT8`` frames and GStreamer ``video/x-raw,format=RGB``.
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Optional

import cv2
import numpy as np

from rov_sim_training.training_config import VISIBILITY_PRESETS

BROWNOUT_RGB: tuple[int, int, int] = (110, 95, 65)
SILT_BROWNOUT_THRESHOLD: float = 0.02

# RGB color palette for crisp HUD readability on RGB_INT8 frames
_COLOR_WHITE = (245, 248, 250)
_COLOR_MUTED = (180, 200, 210)
_COLOR_CYAN = (85, 220, 240)
_COLOR_GREEN = (75, 220, 115)
_COLOR_AMBER = (250, 195, 55)
_COLOR_RED = (245, 75, 75)
_COLOR_BORDER = (45, 115, 135)
_COLOR_BAR_BG = (35, 50, 60)
_COLOR_PASS_BG = (25, 130, 55)
_COLOR_FAIL_BG = (175, 35, 35)
_COLOR_INFO_BG = (40, 80, 105)


def _ascii_safe(text: Any) -> str:
    """Sanitize strings to pure ASCII so OpenCV Hershey fonts render cleanly."""
    s = str(text)
    s = s.replace("\u2014", "-").replace("\u2013", "-").replace("\u00b0", "deg")
    return s.encode("ascii", errors="replace").decode("ascii")


def _fmt_mmss(seconds: Any) -> str:
    try:
        val = float(seconds)
        if not math.isfinite(val):
            val = 0.0
    except (TypeError, ValueError):
        val = 0.0
    total = max(0, int(round(val)))
    return f"{total // 60:02d}:{total % 60:02d}"


def _safe_float(val: Any, default: float = 0.0) -> float:
    try:
        out = float(val)
        return out if math.isfinite(out) else default
    except (TypeError, ValueError):
        return default


def _safe_int(val: Any, default: int = 0) -> int:
    try:
        return int(val)
    except (TypeError, ValueError):
        return default


def apply_beer_lambert_fog(
    rgb: np.ndarray,
    depth_m: np.ndarray,
    beta_rgb: tuple[float, float, float],
    bg_rgb: tuple[int, int, int],
    far_clip: float,
) -> np.ndarray:
    """Apply vectorized Beer-Lambert spectral underwater attenuation.

    Computes ``I_out = I_rgb * exp(-beta * d) + bg * (1 - exp(-beta * d))``
    per RGB channel.  Non-finite (``NaN``, ``+inf``, ``-inf``) and ``<= 0``
    depth samples are clamped to ``far_clip`` prior to ``np.exp`` so sky/far
    returns attenuate smoothly to background water without NaN or black spots.
    """
    far = max(float(far_clip), 1e-3)
    d = np.asarray(depth_m, dtype=np.float32)
    if d.ndim == 3 and d.shape[2] == 1:
        d = d[:, :, 0]

    invalid = (~np.isfinite(d)) | (d <= 0.0)
    d_clean = np.where(invalid, far, d)
    d_clean = np.clip(d_clean, 0.0, far)

    h, w = rgb.shape[:2]
    if d_clean.shape[:2] != (h, w):
        d_clean = cv2.resize(d_clean, (w, h), interpolation=cv2.INTER_LINEAR)

    beta = np.asarray(beta_rgb, dtype=np.float32).reshape(1, 1, 3)
    bg = np.asarray(bg_rgb, dtype=np.float32).reshape(1, 1, 3)

    transmittance = np.exp(-beta * d_clean[:, :, None])
    rgb_f = np.asarray(rgb, dtype=np.float32)
    out = rgb_f * transmittance + bg * (1.0 - transmittance)
    return np.clip(np.rint(out), 0.0, 255.0).astype(np.uint8)


def apply_sediment_brownout(rgb: np.ndarray, silt_level: float) -> np.ndarray:
    """Blend warm muddy-brown haze ``(110, 95, 65)`` and box blur scaled by ``silt_level``."""
    s = _safe_float(silt_level, 0.0)
    if s <= SILT_BROWNOUT_THRESHOLD:
        return rgb

    s = min(1.0, max(0.0, s))
    k = 1 + 2 * int(round(7.0 * s))
    blurred = cv2.blur(rgb, (k, k)) if k > 1 else rgb

    alpha = min(0.88, 0.85 * s)
    brown = np.asarray(BROWNOUT_RGB, dtype=np.float32).reshape(1, 1, 3)
    out = blurred.astype(np.float32) * (1.0 - alpha) + brown * alpha
    return np.clip(np.rint(out), 0.0, 255.0).astype(np.uint8)


def _put_text(
    img: np.ndarray,
    text: str,
    org: tuple[int, int],
    scale: float,
    color: tuple[int, int, int],
    thickness: int = 1,
) -> None:
    safe = _ascii_safe(text)
    cv2.putText(
        img,
        safe,
        org,
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        thickness,
        cv2.LINE_AA,
    )


def _put_text_right(
    img: np.ndarray,
    text: str,
    right_x: int,
    baseline_y: int,
    scale: float,
    color: tuple[int, int, int],
    thickness: int = 1,
) -> None:
    safe = _ascii_safe(text)
    (tw, _th), _base = cv2.getTextSize(
        safe, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness
    )
    x = max(4, right_x - tw)
    _put_text(img, safe, (x, baseline_y), scale, color, thickness)


def draw_scoring_hud(
    rgb: np.ndarray,
    status: Optional[Mapping[str, Any]],
    flags: Optional[Mapping[str, Any]],
) -> np.ndarray:
    """Draw a crisp margin scoring HUD on a copy of ``rgb`` (RGB channel order).

    Renders safely when ``status`` is ``None`` or incomplete.  Top and bottom
    bars stay inside the outer ~14% margins so the center FPV view remains
    unobstructed; completion banners (``PASSED`` / ``FAILED``) appear in the
    center-top band just beneath the top margin.
    """
    out = rgb.copy()
    h, w = out.shape[:2]
    if h < 24 or w < 64:
        return out

    fl = flags if isinstance(flags, Mapping) else {}
    st = status if isinstance(status, Mapping) else None

    top_h = min(h // 3, max(36, int(round(h * 0.135))))
    bot_h = min(h // 3, max(36, int(round(h * 0.135))))
    pad = max(6, int(round(w * 0.012)))
    scale = max(0.32, min(0.75, (w / 640.0) * 0.42))
    thick = 1

    # Semi-transparent dark backdrop strips strictly inside top & bottom margins
    out[:top_h, :] = np.clip(
        out[:top_h, :].astype(np.float32) * 0.40 + 8.0, 0.0, 255.0
    ).astype(np.uint8)
    out[h - bot_h :, :] = np.clip(
        out[h - bot_h :, :].astype(np.float32) * 0.40 + 8.0, 0.0, 255.0
    ).astype(np.uint8)
    cv2.line(out, (0, top_h - 1), (w - 1, top_h - 1), _COLOR_BORDER, 1)
    cv2.line(out, (0, h - bot_h), (w - 1, h - bot_h), _COLOR_BORDER, 1)

    top_y1 = max(12, int(round(top_h * 0.40)))
    top_y2 = max(top_y1 + 12, int(round(top_h * 0.82)))
    bot_y1 = h - bot_h + max(13, int(round(bot_h * 0.44)))

    vis = str(
        (st.get("visibility") if st else None) or fl.get("visibility") or "clear"
    ).upper()
    depth_fog_on = bool(fl.get("depth_fog", False))

    if st is None:
        _put_text(out, "PILOT TRAINING | WAIT", (pad, top_y1), scale, _COLOR_CYAN, thick)
        _put_text(out, "SCORE -- | HITS --", (pad, top_y2), scale, _COLOR_MUTED, thick)

        _put_text_right(out, f"VIS {vis}", w - pad, top_y1, scale, _COLOR_WHITE, thick)
        chips = ["FOG"] if depth_fog_on else []
        if chips:
            _put_text_right(
                out, " | ".join(chips), w - pad, top_y2, scale, _COLOR_CYAN, thick
            )

        _put_text(
            out,
            "WAITING FOR TELEMETRY (/training/status_json)",
            (pad, bot_y1),
            scale,
            _COLOR_MUTED,
            thick,
        )
        return out

    state = str(st.get("state", "READY")).upper()
    level = _safe_int(st.get("level", 1), 1)
    level_name = str(st.get("level_name", ""))
    elapsed_s = _safe_float(st.get("elapsed_s", 0.0), 0.0)
    par_time_s = _safe_float(st.get("par_time_s", 0.0), 0.0)
    score = _safe_int(st.get("score", 100), 100)
    grade = str(st.get("grade", "A")).upper()
    hits = _safe_int(st.get("hits", 0), 0)
    max_hits = _safe_int(st.get("max_hits", 5), 5)
    gates_cleared = _safe_int(st.get("gates_cleared", 0), 0)
    gates_total = _safe_int(st.get("gates_total", 0), 0)
    cable_err_m = _safe_float(st.get("cable_err_m", 0.0), 0.0)
    orbit_pct = _safe_float(st.get("orbit_pct", 0.0), 0.0)
    standoff_m = _safe_float(st.get("standoff_m", 0.0), 0.0)
    net_turns = _safe_float(st.get("net_turns", 0.0), 0.0)
    silt_level = _safe_float(st.get("silt_level", 0.0), 0.0)
    cur_spd = _safe_float(st.get("current_speed", 0.0), 0.0)
    cur_dir = _safe_float(st.get("current_dir", 0.0), 0.0)
    banner = str(st.get("banner", "") or "").strip()

    raw_warnings = st.get("warnings") or []
    warn_items: list[str] = []
    if isinstance(raw_warnings, (list, tuple)):
        for item in raw_warnings:
            tok = _ascii_safe(item).strip().upper()
            if tok and tok not in warn_items:
                warn_items.append(tok)
    if silt_level > SILT_BROWNOUT_THRESHOLD and "SILT" not in warn_items:
        warn_items.append("SILT")
    if depth_fog_on and "FOG" not in warn_items:
        warn_items.append("FOG")

    # Top-left: level, clock, score, hits
    lvl_label = f"LVL {level} ({level_name})" if level_name else f"LVL {level}"
    time_label = (
        f"{_fmt_mmss(elapsed_s)}/{_fmt_mmss(par_time_s)}"
        if par_time_s > 0.0
        else _fmt_mmss(elapsed_s)
    )
    _put_text(
        out,
        f"{lvl_label} | {time_label}",
        (pad, top_y1),
        scale,
        _COLOR_WHITE,
        thick,
    )

    if state == "FREE":
        row2_left = f"FREE MODE | HITS {hits}/{max_hits}"
        row2_color = _COLOR_CYAN
    else:
        prefix = f"[{state}] " if state in ("READY", "PASSED", "FAILED") else ""
        row2_left = f"{prefix}SCORE {score} ({grade}) | HITS {hits}/{max_hits}"
        if state == "FAILED" or hits >= max_hits:
            row2_color = _COLOR_RED
        elif hits >= max(1, max_hits - 1) or score < 75:
            row2_color = _COLOR_AMBER
        else:
            row2_color = _COLOR_GREEN
    _put_text(out, row2_left, (pad, top_y2), scale, row2_color, thick)

    # Top-right: current vector, visibility, active warnings
    cur_text = f"CUR {cur_spd:.2f}m/s @ {cur_dir:.0f}deg | VIS {vis}"
    _put_text_right(out, cur_text, w - pad, top_y1, scale, _COLOR_CYAN, thick)

    if warn_items:
        warn_text = " | ".join(warn_items)
        urgent = any("SNAG" in item or "FAIL" in item for item in warn_items)
        only_info = all(item == "FOG" for item in warn_items)
        warn_color = (
            _COLOR_RED if urgent else (_COLOR_CYAN if only_info else _COLOR_AMBER)
        )
        _put_text_right(out, warn_text, w - pad, top_y2, scale, warn_color, thick)

    # Bottom bar: objective progress + compact progress bar
    orbit_deg = int(round(max(0.0, min(100.0, orbit_pct)) * 3.6))
    if gates_total > 0 and level == 1:
        obj_text = f"GATE {gates_cleared}/{gates_total} | CABLE ERR {cable_err_m:.2f}m"
        progress = gates_cleared / max(1, gates_total)
    elif gates_total > 0:
        obj_text = (
            f"GATE {gates_cleared}/{gates_total} | CAB {cable_err_m:.1f}m | "
            f"ORBIT {orbit_deg}deg | DIST {standoff_m:.1f}m | TURNS {net_turns:+.1f}"
        )
        progress = 0.5 * (gates_cleared / max(1, gates_total)) + 0.5 * (
            orbit_pct / 100.0
        )
    elif level in (2, 3) or orbit_pct > 0.0:
        obj_text = (
            f"ORBIT {orbit_deg}deg ({orbit_pct:.0f}%) | "
            f"DIST {standoff_m:.1f}m | TURNS {net_turns:+.2f}"
        )
        progress = orbit_pct / 100.0
    else:
        obj_text = f"STATE {state} | {lvl_label}"
        progress = 0.0

    progress = max(0.0, min(1.0, progress))
    _put_text(out, obj_text, (pad, bot_y1), scale, _COLOR_WHITE, thick)

    bar_h = max(6, int(round(bot_h * 0.22)))
    bar_y1 = h - max(5, int(round(bot_h * 0.14)))
    bar_y0 = max(h - bot_h + 2, bar_y1 - bar_h)
    bar_x0 = pad
    bar_x1 = w - pad
    cv2.rectangle(out, (bar_x0, bar_y0), (bar_x1, bar_y1), _COLOR_BAR_BG, -1)
    fill_x1 = bar_x0 + int(round((bar_x1 - bar_x0) * progress))
    if fill_x1 > bar_x0:
        fill_color = (
            _COLOR_RED
            if state == "FAILED"
            else (_COLOR_GREEN if progress >= 0.999 or state == "PASSED" else _COLOR_CYAN)
        )
        cv2.rectangle(out, (bar_x0, bar_y0), (fill_x1, bar_y1), fill_color, -1)
    cv2.rectangle(out, (bar_x0, bar_y0), (bar_x1, bar_y1), _COLOR_BORDER, 1)

    # Center-top completion/fail banner (just beneath top bar, above center ROI)
    if not banner and state == "PASSED":
        banner = f"PASS - GRADE {grade} ({score})"
    elif not banner and state == "FAILED":
        fail_reason = str(st.get("fail_reason") or "FAILED").upper()
        banner = f"FAIL - {fail_reason}"
    elif (
        not banner
        and state == "ACTIVE"
        and level == 4
        and gates_cleared >= gates_total
        and orbit_pct >= 100.0
        and abs(net_turns) <= 0.6
    ):
        banner = "RETURN TO START"

    if banner:
        safe_banner = _ascii_safe(banner)
        b_scale = max(0.45, min(0.85, (w / 640.0) * 0.58))
        b_thick = max(1, int(round(w / 640.0 * 1.5)))
        (tw, th), _ = cv2.getTextSize(
            safe_banner, cv2.FONT_HERSHEY_SIMPLEX, b_scale, b_thick
        )
        box_w = min(w - 2 * pad, tw + 24)
        box_h = min(max(24, th + 14), max(24, h - top_h - bot_h - 8))
        bx0 = max(pad, (w - box_w) // 2)
        bx1 = min(w - pad, bx0 + box_w)
        by0 = top_h + 4
        by1 = min(h - bot_h - 4, by0 + box_h)
        if by1 > by0 + 8:
            if state == "PASSED" or safe_banner.upper().startswith("PASS"):
                bg_col = _COLOR_PASS_BG
            elif state == "FAILED" or safe_banner.upper().startswith("FAIL"):
                bg_col = _COLOR_FAIL_BG
            else:
                bg_col = _COLOR_INFO_BG
            cv2.rectangle(out, (bx0, by0), (bx1, by1), bg_col, -1)
            cv2.rectangle(out, (bx0, by0), (bx1, by1), _COLOR_WHITE, 1)
            tx = max(bx0 + 6, (bx0 + bx1 - tw) // 2)
            ty = min(by1 - 4, by0 + (by1 - by0 + th) // 2)
            _put_text(out, safe_banner, (tx, ty), b_scale, _COLOR_WHITE, b_thick)

    return out


def process_fpv_frame(
    rgb: np.ndarray,
    depth_m: Optional[np.ndarray],
    status: Optional[Mapping[str, Any]],
    cfg_dict: Optional[Mapping[str, Any]],
) -> np.ndarray:
    """Run Beer-Lambert fog -> 2D brownout -> HUD pipeline with zero-copy bypass.

    Returns ``rgb`` directly (without copying or drawing) when ``hud_overlay``
    is False, ``depth_fog`` is False (or ``depth_m`` is None), and 2D brownout
    is inactive (``silt_level <= 0.02``, ``sediment_mode == "3d"``, or
    ``sediment_plume is False``).
    """
    cfg = cfg_dict if isinstance(cfg_dict, Mapping) else {}
    depth_fog = bool(cfg.get("depth_fog", False))
    hud_overlay = bool(cfg.get("hud_overlay", True))
    sediment_mode = str(cfg.get("sediment_mode", "hybrid")).strip().lower()

    sediment_plume = cfg.get("sediment_plume", None)
    if (
        sediment_plume is None
        and isinstance(status, Mapping)
        and "sediment_plume" in status
    ):
        sediment_plume = bool(status["sediment_plume"])
    allow_2d_brownout = (sediment_mode in ("hybrid", "2d")) and (
        sediment_plume is not False
    )

    silt_level = (
        _safe_float(status.get("silt_level", 0.0), 0.0)
        if isinstance(status, Mapping)
        else 0.0
    )

    want_fog = depth_fog and (depth_m is not None)
    want_brownout = allow_2d_brownout and (silt_level > SILT_BROWNOUT_THRESHOLD)

    if not want_fog and not want_brownout and not hud_overlay:
        return rgb

    vis_raw = str(cfg.get("visibility", "") or "").strip().lower()
    if not vis_raw and isinstance(status, Mapping):
        vis_raw = str(status.get("visibility", "") or "").strip().lower()
    vis = vis_raw if vis_raw in VISIBILITY_PRESETS else "clear"
    preset = VISIBILITY_PRESETS[vis]

    scale = str(cfg.get("scale", "") or "").strip().lower()
    if not scale and isinstance(status, Mapping):
        scale = str(status.get("scale", "") or "").strip().lower()

    frame = rgb
    if want_fog:
        beta_rgb = cfg.get("beta_rgb") or preset["beta_rgb"]
        bg_rgb = cfg.get("bg_rgb") or preset["bg_rgb"]
        far_override = cfg.get("far_clip")
        if far_override is not None and _safe_float(far_override, 0.0) > 0.0:
            far_clip = float(far_override)
        else:
            far_clip = float(
                preset["far_clip_big"] if scale == "big" else preset["far_clip"]
            )
        frame = apply_beer_lambert_fog(frame, depth_m, beta_rgb, bg_rgb, far_clip)

    if want_brownout:
        frame = apply_sediment_brownout(frame, silt_level)

    if hud_overlay:
        hud_flags = {
            "visibility": vis,
            "depth_fog": depth_fog,
            "sediment_mode": sediment_mode,
        }
        frame = draw_scoring_hud(frame, status, hud_flags)

    return frame
