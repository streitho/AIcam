#!/usr/bin/env python3
"""
Generate the built-in 240x240 @ 24fps AIcam ESP32-P4-EYE boot movie (main/boot_movie.mjpeg)
or convert any MP4/MOV/GIF/AVI into an ESP32-P4 hardware-JPEG-compatible MJPEG file
for /sdcard/boot.mjpeg or /spiffs/boot.mjpeg.

Built-in 3-Act Sequence (112 frames @ 24fps = 4.67s):
  - Act I   (0..43)  : 60GHz MR60FDA2 polar radar locks onto the fighter's neural/Doppler
                       signature (extracted from 360.mp4) as he bows, enters guard, and
                       advances from 3.2m right up to point-blank range (0.2m).
  - Act II  (44..69) : Fighter unleashes a close-range horizontal Muay Thai elbow strike
                       straight into the radar core — fracturing & shattering the 60GHz
                       radar HUD into flying vector shards, sparks, and glitch slices.
  - Act III (70..111): Out of the shattered radar embers, the 3D AIcam Neural Core &
                       cybernetic P4-EYE 8-blade iris open and lock focus with the
                       "AIcam / ESP32-P4 NEURAL VISION" splash & boot bar.

Usage:
  python3 tools/make_boot_movie.py                         # Generate built-in main/boot_movie.mjpeg
  python3 tools/make_boot_movie.py --input clip.mp4 --output boot.mjpeg --fps 24 --max-sec 5
"""

import argparse
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
SIGNATURE_NPZ = TOOLS_DIR / "fighter_signature.npz"


def clamp01(t: float) -> float:
    return max(0.0, min(1.0, float(t)))


def ease_out_cubic(t: float) -> float:
    t = clamp01(t)
    return 1.0 - (1.0 - t) ** 3


def ease_in_cubic(t: float) -> float:
    t = clamp01(t)
    return t * t * t


def ease_in_out(t: float) -> float:
    t = clamp01(t)
    return t * t * (3.0 - 2.0 * t)


def encode_baseline_jpeg(bgr_240: np.ndarray, quality: int = 80) -> bytes:
    """Encode a 240x240 BGR image as baseline sequential JPEG (ESP32-P4 HW decoder safe)."""
    params = [
        int(cv2.IMWRITE_JPEG_QUALITY), int(quality),
        int(cv2.IMWRITE_JPEG_PROGRESSIVE), 0,
        int(cv2.IMWRITE_JPEG_OPTIMIZE), 0,
    ]
    ok, buf = cv2.imencode(".jpg", bgr_240, params)
    if not ok:
        raise RuntimeError("cv2.imencode failed")
    return buf.tobytes()


class FighterSignatureBank:
    """Pre-segmented fighter luma + alpha masks from 360.mp4 (frames #4..#64)."""

    def __init__(self, npz_path: Path = SIGNATURE_NPZ):
        if not npz_path.is_file():
            raise FileNotFoundError(f"Missing fighter signature bank: {npz_path}")
        data = np.load(str(npz_path))
        self.indices = data["indices"]  # [4..64]
        self.luma = data["luma"]        # (N, 280, 160) uint8
        self.mask = data["mask"]        # (N, 280, 160) uint8

    def sample(self, src_frame_float: float):
        """Interpolate fighter luma + mask at an exact source video frame index (4.0 .. 64.0)."""
        pos = float(np.clip(src_frame_float - float(self.indices[0]), 0.0, len(self.indices) - 1.001))
        i0 = int(math.floor(pos))
        i1 = min(len(self.indices) - 1, i0 + 1)
        frac = pos - i0
        if frac < 1e-3 or i0 == i1:
            return self.luma[i0].astype(np.float32), self.mask[i0].astype(np.float32) / 255.0
        l = (1.0 - frac) * self.luma[i0].astype(np.float32) + frac * self.luma[i1].astype(np.float32)
        m = ((1.0 - frac) * self.mask[i0].astype(np.float32) + frac * self.mask[i1].astype(np.float32)) / 255.0
        return l, m


def _build_shatter_shards(seed: int = 42):
    """Pre-generate deterministic radar/HUD glass shards radiating from elbow impact (132, 104)."""
    rng = np.random.default_rng(seed)
    ix, iy = 132.0, 104.0
    shards = []
    for k in range(42):
        ang = (k / 42.0) * 2.0 * math.pi + rng.uniform(-0.08, 0.08)
        r0 = rng.uniform(6.0, 78.0)
        sx = ix + r0 * math.cos(ang)
        sy = iy + r0 * math.sin(ang)
        speed = rng.uniform(3.2, 10.5) * (1.25 - 0.45 * (r0 / 80.0))
        vx = math.cos(ang) * speed + rng.uniform(0.8, 2.4)  # biased right by left-to-right elbow slash!
        vy = math.sin(ang) * speed + rng.uniform(-1.0, 1.2)
        size = rng.uniform(6.0, 18.0)
        n_verts = int(rng.integers(3, 5))
        verts = []
        for v in range(n_verts):
            va = (v / n_verts) * 2.0 * math.pi + rng.uniform(-0.3, 0.3)
            vr = size * rng.uniform(0.55, 1.05)
            verts.append((vr * math.cos(va), vr * math.sin(va)))
        spin = rng.uniform(-0.38, 0.38)
        is_hot = bool(k % 3 == 0)
        shards.append({
            "x": sx, "y": sy, "vx": vx, "vy": vy,
            "verts": verts, "spin": spin, "hot": is_hot,
        })

    # Pre-generate radial spiderweb crack polylines from impact point (132, 104)
    cracks = []
    for c in range(14):
        base_a = (c / 14.0) * 2.0 * math.pi + rng.uniform(-0.12, 0.12)
        pts = [(int(ix), int(iy))]
        cur_r = 0.0
        cur_a = base_a
        for step in range(6):
            cur_r += rng.uniform(16.0, 28.0)
            cur_a += rng.uniform(-0.18, 0.18)
            pts.append((int(ix + cur_r * math.cos(cur_a)), int(iy + cur_r * math.sin(cur_a))))
        cracks.append(pts)

    return shards, cracks


SHARDS, CRACKS = _build_shatter_shards()

# Icosahedron 3D vertices & edges for Act III AIcam Neural Core
_PHI = (1.0 + math.sqrt(5.0)) / 2.0
_ICO_V = np.array([
    [-1,  _PHI, 0], [ 1,  _PHI, 0], [-1, -_PHI, 0], [ 1, -_PHI, 0],
    [0, -1,  _PHI], [0,  1,  _PHI], [0, -1, -_PHI], [0,  1, -_PHI],
    [ _PHI, 0, -1], [ _PHI, 0,  1], [-_PHI, 0, -1], [-_PHI, 0,  1],
], dtype=np.float32)
_ICO_V /= np.linalg.norm(_ICO_V[0])
_ICO_EDGES = [
    (i, j)
    for i in range(len(_ICO_V))
    for j in range(i + 1, len(_ICO_V))
    if abs(np.linalg.norm(_ICO_V[i] - _ICO_V[j]) - 1.0515) < 0.15
]


def draw_radar_hud(
    canvas: np.ndarray,
    idx: int,
    dist_m: float,
    alert: float,
    sweep_deg: float,
    alpha: float = 1.0,
    show_text: bool = True,
):
    """Render the 60GHz MR60FDA2 polar radar HUD."""
    if alpha <= 0.01:
        return canvas
    cx, cy = 120, 116
    over = canvas.copy()

    # Color shifts from emerald-cyan (far) -> amber-red warning (close proximity < 0.8m)
    c_main = (
        int((195 * (1.0 - alert) + 35 * alert)),
        int((245 * (1.0 - 0.38 * alert))),
        int((35 * (1.0 - alert) + 255 * alert)),
    )
    c_dim = (max(18, c_main[0] // 2), max(22, c_main[1] // 2), max(12, c_main[2] // 2))

    # Radar concentric range rings + glowing center bullseye
    for r in (26, 54, 82, 108):
        cv2.circle(over, (cx, cy), r, c_dim, 1, cv2.LINE_AA)
    cv2.circle(over, (cx, cy), 8, c_main, 1, cv2.LINE_AA)
    cv2.circle(over, (cx, cy), 2, c_main, -1, cv2.LINE_AA)
    cv2.line(over, (cx - 108, cy), (cx + 108, cy), (c_dim[0] // 2, c_dim[1] // 2, c_dim[2] // 2), 1, cv2.LINE_AA)
    cv2.line(over, (cx, cy - 96), (cx, cy + 96), (c_dim[0] // 2, c_dim[1] // 2, c_dim[2] // 2), 1, cv2.LINE_AA)

    # Degree tick marks around outer perimeter
    for deg in range(0, 360, 15):
        rad = math.radians(deg)
        r_in = 102 if deg % 45 == 0 else 105
        p0 = (int(cx + r_in * math.cos(rad)), int(cy + r_in * math.sin(rad)))
        p1 = (int(cx + 109 * math.cos(rad)), int(cy + 109 * math.sin(rad)))
        cv2.line(over, p0, p1, c_dim, 1, cv2.LINE_AA)

    # Rotating 60GHz sweep fan (trailing phosphor wedge)
    fan_overlay = over.copy()
    for step in range(14):
        a0 = sweep_deg - step * 3.2
        col_f = (
            int(c_main[0] * (1.0 - step / 14.0) * 0.50),
            int(c_main[1] * (1.0 - step / 14.0) * 0.50),
            int(c_main[2] * (1.0 - step / 14.0) * 0.50),
        )
        cv2.ellipse(fan_overlay, (cx, cy), (107, 107), 0, a0 - 3.5, a0, col_f, -1, cv2.LINE_AA)
    over = cv2.addWeighted(fan_overlay, 0.40, over, 0.60, 0)

    # Leading radar beam line
    lead_rad = math.radians(sweep_deg)
    lx = int(cx + 108 * math.cos(lead_rad))
    ly = int(cy + 108 * math.sin(lead_rad))
    cv2.line(over, (cx, cy), (lx, ly), c_main, 2, cv2.LINE_AA)

    if show_text:
        hdr = "60GHz PROXIMITY !!" if alert > 0.6 else "60GHz MR60 RADAR"
        cv2.putText(over, hdr, (14, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.42, c_main, 1, cv2.LINE_AA)
        cv2.putText(over, f"RNG {dist_m:0.2f}m", (12, 232), cv2.FONT_HERSHEY_SIMPLEX, 0.40, c_main, 1, cv2.LINE_AA)
        cv2.putText(over, "SIG: FIGHTER", (134, 232), cv2.FONT_HERSHEY_SIMPLEX, 0.39, c_main, 1, cv2.LINE_AA)

    return cv2.addWeighted(over, alpha, canvas, 1.0 - alpha, 0)


def composite_fighter_signature(
    canvas: np.ndarray,
    luma_src: np.ndarray,
    mask_src: np.ndarray,
    scale: float,
    anchor_y_ratio: float,
    alert: float,
    scan_phase: float,
    opacity: float = 1.0,
    x_shift: int = 0,
):
    """
    Render the fighter as a glowing 60GHz millimeter-wave + neural hologram signature
    at dynamic approach scale (`scale` grows from 0.36 far away -> 1.52 point-blank elbow strike!).
    """
    if opacity <= 0.01:
        return canvas, (120, 110, 40, 80)

    H, W = 240, 240
    # Base full-body size at scale=1.0 is (152, 266)
    tw = max(24, int(round(152 * scale)))
    th = max(40, int(round(266 * scale)))

    luma_r = cv2.resize(luma_src, (tw, th), interpolation=cv2.INTER_LINEAR)
    mask_r = cv2.resize(mask_src, (tw, th), interpolation=cv2.INTER_LINEAR)

    # Place horizontally centered (+ optional strike lunge x_shift), and vertically so
    # as scale increases past 0.85, camera frames upper body, shoulders, head & elbow!
    x0 = (W - tw) // 2 + x_shift
    # anchor_y_ratio controls which vertical fraction of the fighter aligns with screen y=118
    y0 = int(round(118 - th * anchor_y_ratio))

    # Compute overlapping ROI on 240x240 canvas
    cx0, cy0 = max(0, x0), max(0, y0)
    cx1, cy1 = min(W, x0 + tw), min(H, y0 + th)
    if cx1 <= cx0 or cy1 <= cy0:
        return canvas, (120, 110, 40, 80)

    sx0, sy0 = cx0 - x0, cy0 - y0
    sx1, sy1 = sx0 + (cx1 - cx0), sy0 + (cy1 - cy0)

    l_roi = luma_r[sy0:sy1, sx0:sx1] / 255.0
    m_roi = np.clip((mask_r[sy0:sy1, sx0:sx1] - 0.18) / 0.65, 0.0, 1.0)

    # Extract crisp holographic outer rim + subtle anatomical relief that preserves clear face & elbow detail
    m_u8 = (m_roi * 255.0).astype(np.uint8)
    l_u8 = (l_roi * 255.0).astype(np.uint8)
    outer_edge = cv2.morphologyEx(m_u8, cv2.MORPH_GRADIENT, np.ones((2, 2), np.uint8))
    outer_glow = cv2.GaussianBlur(outer_edge.astype(np.float32) / 255.0, (3, 3), 0) * 1.15

    sobel_x = cv2.Sobel(l_u8, cv2.CV_32F, 1, 0, ksize=3)
    sobel_y = cv2.Sobel(l_u8, cv2.CV_32F, 0, 1, ksize=3)
    muscle_edge = np.clip(np.sqrt(sobel_x ** 2 + sobel_y ** 2) / 280.0, 0.0, 1.0) * m_roi

    # Fine 60GHz millimeter-wave scan modulation across body
    yy = np.arange(cy0, cy1, dtype=np.float32)[:, None]
    scan_wave = 0.90 + 0.10 * np.sin(yy * 1.45 - scan_phase * 10.0)
    radar_band = np.exp(-((yy - (18.0 + ((scan_phase * 190.0) % 200.0))) ** 2) / 65.0) * 0.65

    # Palette transitions from neon cyan-emerald hologram -> fiery amber-cyan kinetic strike
    l_curved = np.clip((l_roi - 0.08) / 0.88, 0.0, 1.0) ** 1.12
    holo = np.zeros((cy1 - cy0, cx1 - cx0, 3), dtype=np.float32)
    core_b = (22.0 + 225.0 * l_curved) * (1.0 - 0.48 * alert)
    core_g = (18.0 + 230.0 * (l_curved ** 0.95))
    core_r = (8.0 + 95.0 * (l_curved ** 1.4)) * (1.0 - alert) + (38.0 + 215.0 * l_curved) * alert

    holo[:, :, 0] = (core_b * scan_wave + 105.0 * muscle_edge * (1.0 - 0.45 * alert) + 140.0 * radar_band) * m_roi + 245.0 * outer_glow * (1.0 - 0.55 * alert)
    holo[:, :, 1] = (core_g * scan_wave + 125.0 * muscle_edge + 180.0 * radar_band) * m_roi + 250.0 * outer_glow
    holo[:, :, 2] = (core_r * scan_wave + (45.0 + 125.0 * alert) * muscle_edge + 120.0 * alert * radar_band) * m_roi + (75.0 + 180.0 * alert) * outer_glow

    out = canvas.copy().astype(np.float32)
    alpha_map = np.clip(m_roi * 0.88 + outer_glow * 0.65, 0.0, 1.0)[:, :, None] * opacity
    roi_dst = out[cy0:cy1, cx0:cx1]
    out[cy0:cy1, cx0:cx1] = roi_dst * (1.0 - alpha_map) + np.clip(holo, 0.0, 255.0) * alpha_map

    # Return updated frame + bounding box of visible fighter for target-lock brackets
    ys, xs = np.where(m_roi > 0.35)
    if len(xs) > 10:
        bx0, by0 = int(cx0 + xs.min()), int(cy0 + ys.min())
        bx1, by1 = int(cx0 + xs.max()), int(cy0 + ys.max())
    else:
        bx0, by0, bx1, by1 = cx0, cy0, cx1, cy1
    return np.clip(out, 0, 255).astype(np.uint8), (bx0, by0, bx1, by1)


def draw_target_reticle(frame: np.ndarray, bbox, alert: float):
    """Draw dynamic AIcam YOLO/Radar target-lock corner brackets on the approaching fighter."""
    bx0, by0, bx1, by1 = bbox
    col = (
        int(210 * (1.0 - alert) + 40 * alert),
        int(250 * (1.0 - 0.3 * alert)),
        int(40 * (1.0 - alert) + 255 * alert),
    )
    bl = max(7, min(16, (bx1 - bx0) // 5))
    for sx, sy in ((bx0, by0), (bx1, by0), (bx0, by1), (bx1, by1)):
        dx = bl if sx == bx0 else -bl
        dy = bl if sy == by0 else -bl
        cv2.line(frame, (sx, sy), (sx + dx, sy), col, 2, cv2.LINE_AA)
        cv2.line(frame, (sx, sy), (sx, sy + dy), col, 2, cv2.LINE_AA)
    # Chest / strike center crosshair
    tx = (bx0 + bx1) // 2
    ty = by0 + int((by1 - by0) * 0.34)
    cv2.circle(frame, (tx, ty), 5, col, 1, cv2.LINE_AA)


def render_act3_neural_eye(idx_local: int, total_local: int) -> np.ndarray:
    """
    Act III (frames 70..111): 3D AIcam Icosahedral Neural Core morphing into
    the Cybernetic P4-EYE Iris, 8-blade shutter, focus lock & "AIcam" splash.
    """
    W = H = 240
    cx, cy = 120, 104
    p = idx_local / max(1, total_local - 1)

    yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
    dx = xx - cx
    dy = yy - cy
    dist = np.sqrt(dx * dx + dy * dy)
    angle = np.arctan2(dy, dx)

    glow_strength = ease_out_cubic(min(1.0, p / 0.30))
    bg_glow = np.exp(-(dist * dist) / (2.0 * (60.0 + 28.0 * glow_strength) ** 2))
    img = np.zeros((H, W, 3), dtype=np.float32)
    img[:, :, 0] = 16.0 + 100.0 * bg_glow * glow_strength
    img[:, :, 1] = 10.0 + 70.0 * bg_glow * glow_strength
    img[:, :, 2] = 6.0  + 24.0 * bg_glow * glow_strength

    for r0 in (44, 70, 96):
        ring = np.exp(-((dist - r0) ** 2) / 1.8)
        img[:, :, 0] += 34.0 * ring * glow_strength
        img[:, :, 1] += 44.0 * ring * glow_strength

    # Cybernetic iris energy fibers (p=0.14..1.0)
    iris_open = ease_in_out((p - 0.10) / 0.38)
    iris_r_outer = 60.0 * iris_open
    iris_r_inner = 19.0 * iris_open + 4.0 * math.sin(p * math.pi * 3.0) * iris_open
    if iris_open > 0.02:
        spin = p * 3.6
        fibers = 0.5 + 0.5 * np.sin(angle * 24.0 + spin * 3.0 + dist * 0.14)
        fibers2 = 0.5 + 0.5 * np.cos(angle * 12.0 - spin * 2.0 - dist * 0.09)
        iris_band = ((dist >= iris_r_inner) & (dist <= iris_r_outer)).astype(np.float32)
        radial_env = np.clip(
            1.0 - np.abs(dist - (iris_r_inner + iris_r_outer) * 0.5) / max(1.0, (iris_r_outer - iris_r_inner) * 0.52),
            0.0, 1.0,
        )
        energy = iris_band * (0.35 + 0.65 * fibers * 0.7 + 0.3 * fibers2) * (0.35 + 0.65 * radial_env)
        inner_blend = np.clip(1.0 - (dist - iris_r_inner) / max(1.0, iris_r_outer - iris_r_inner), 0.0, 1.0) ** 2
        img[:, :, 0] += (230.0 * (1.0 - 0.5 * inner_blend)) * energy
        img[:, :, 1] += (250.0 * (0.85 + 0.15 * inner_blend)) * energy
        img[:, :, 2] += (45.0 + 210.0 * inner_blend) * energy

        pupil = (dist < iris_r_inner).astype(np.float32)
        img *= (1.0 - 0.92 * pupil[:, :, None])
        spec_d = np.sqrt((xx - (cx - 10)) ** 2 + (yy - (cy - 10)) ** 2)
        spec = np.exp(-(spec_d * spec_d) / 18.0) * iris_open
        img += 255.0 * spec[:, :, None]

        rim = np.exp(-((dist - iris_r_outer) ** 2) / 3.5) * iris_open
        img[:, :, 0] += 255.0 * rim
        img[:, :, 1] += 245.0 * rim
        img[:, :, 2] += 95.0 * rim

    frame = np.clip(img, 0, 255).astype(np.uint8)

    # Mechanical 8-blade shutter opening early in Act III (p=0.0..0.38)
    blade_close = 1.0 - ease_out_cubic(p / 0.36)
    if blade_close > 0.01:
        r_ap = int(6 + 70 * (1.0 - blade_close))
        overlay = frame.copy()
        rot = p * 1.3
        for b in range(8):
            a0 = rot + b * (2.0 * math.pi / 8.0)
            a1 = a0 + (2.0 * math.pi / 8.0) * 0.96
            p0 = (int(cx + r_ap * math.cos(a0)), int(cy + r_ap * math.sin(a0)))
            p1 = (int(cx + 92 * math.cos(a0 + 0.35)), int(cy + 92 * math.sin(a0 + 0.35)))
            p2 = (int(cx + 92 * math.cos(a1 + 0.35)), int(cy + 92 * math.sin(a1 + 0.35)))
            p3 = (int(cx + r_ap * math.cos(a1)), int(cy + r_ap * math.sin(a1)))
            pts = np.array([p0, p1, p2, p3], dtype=np.int32)
            cv2.fillConvexPoly(overlay, pts, (26, 20, 14), cv2.LINE_AA)
            cv2.polylines(overlay, [pts], True, (220, 210, 50), 1, cv2.LINE_AA)
        alpha_b = min(0.90, blade_close * 1.1)
        frame = cv2.addWeighted(overlay, alpha_b, frame, 1.0 - alpha_b, 0)

    # 3D Rotating Icosahedral AIcam Neural Core (prominent p=0.0..0.55, settles into pupil core)
    core_alpha = 1.0 - 0.55 * ease_in_out((p - 0.38) / 0.40)
    core_rad = 46.0 * (1.0 - 0.55 * ease_in_out((p - 0.22) / 0.42))
    ry = p * 3.4
    rx = 0.45 + p * 1.7
    cy_r, sy_r = math.cos(ry), math.sin(ry)
    cx_r, sx_r = math.cos(rx), math.sin(rx)
    proj = []
    for vx, vy, vz in _ICO_V:
        x1 = vx * cy_r + vz * sy_r
        z1 = -vx * sy_r + vz * cy_r
        y2 = vy * cx_r - z1 * sx_r
        z2 = vy * sx_r + z1 * cx_r
        persp = 3.2 / (3.2 + z2 * 0.55)
        px = int(round(cx + x1 * core_rad * persp))
        py = int(round(cy + y2 * core_rad * persp))
        proj.append((px, py, z2))

    core_layer = frame.copy()
    for i, j in _ICO_EDGES:
        z_avg = 0.5 * (proj[i][2] + proj[j][2])
        bright = 0.55 + 0.45 * clamp01((z_avg + 1.0) * 0.5)
        ecol = (int(240 * bright), int(255 * bright), int(95 * bright))
        cv2.line(core_layer, (proj[i][0], proj[i][1]), (proj[j][0], proj[j][1]), ecol, 1, cv2.LINE_AA)
    for px, py, z2 in proj:
        ncol = (140, 255, 255) if z2 > 0 else (180, 210, 40)
        cv2.circle(core_layer, (px, py), 2, ncol, -1, cv2.LINE_AA)
    frame = cv2.addWeighted(core_layer, core_alpha, frame, 1.0 - core_alpha, 0)

    # Spinning precision reticle arcs + 4 corner focus lock brackets
    ret_a = min(1.0, p / 0.25)
    ang_deg = int(p * 260)
    col_cyan = (int(225 * ret_a), int(248 * ret_a), int(35 * ret_a))
    col_teal = (int(165 * ret_a), int(190 * ret_a), int(25 * ret_a))
    cv2.ellipse(frame, (cx, cy), (72, 72), ang_deg, 0, 58, col_cyan, 2, cv2.LINE_AA)
    cv2.ellipse(frame, (cx, cy), (72, 72), ang_deg + 180, 0, 58, col_cyan, 2, cv2.LINE_AA)
    cv2.ellipse(frame, (cx, cy), (80, 80), -int(ang_deg * 1.3), 20, 95, col_teal, 1, cv2.LINE_AA)
    cv2.ellipse(frame, (cx, cy), (80, 80), -int(ang_deg * 1.3) + 180, 20, 95, col_teal, 1, cv2.LINE_AA)

    lock = ease_out_cubic((p - 0.22) / 0.30)
    pad = int(26 + 20 * (1.0 - lock))
    blen = 14
    bcol = (240, 250, 70) if lock > 0.85 else (170, 195, 40)
    for sx, sy in ((pad, pad - 10), (W - pad, pad - 10), (pad, H - pad - 28), (W - pad, H - pad - 28)):
        dx_s = blen if sx < cx else -blen
        dy_s = blen if sy < cy else -blen
        cv2.line(frame, (sx, sy), (sx + dx_s, sy), bcol, 2, cv2.LINE_AA)
        cv2.line(frame, (sx, sy), (sx, sy + dy_s), bcol, 2, cv2.LINE_AA)

    # Laser optical scanline sweep during focus lock
    if 0.24 < p < 0.62:
        sp = (p - 0.24) / 0.38
        sy = int(22 + sp * 162)
        cv2.line(frame, (18, sy), (W - 18, sy), (245, 255, 150), 1, cv2.LINE_AA)

    # Bold AIcam typography ("AI" in electric cyan with serif capital I + "cam" in pure white)
    if p > 0.28:
        ta = ease_out_cubic((p - 0.28) / 0.25)
        c_ai = (int(240 * ta), int(250 * ta), int(40 * ta))
        c_cam = (int(245 * ta), int(252 * ta), int(255 * ta))
        c2 = (int(215 * ta), int(248 * ta), int(20 * ta))
        cv2.putText(frame, "A", (71, 203), cv2.FONT_HERSHEY_DUPLEX, 0.92, c_ai, 2, cv2.LINE_AA)
        # Crisp serif capital 'I' with tight kerning so "AIcam" reads cleanly
        cv2.line(frame, (96, 182), (96, 203), c_ai, 2, cv2.LINE_AA)
        cv2.line(frame, (92, 182), (100, 182), c_ai, 2, cv2.LINE_AA)
        cv2.line(frame, (92, 203), (100, 203), c_ai, 2, cv2.LINE_AA)
        cv2.putText(frame, "cam", (103, 203), cv2.FONT_HERSHEY_DUPLEX, 0.92, c_cam, 2, cv2.LINE_AA)
        cv2.putText(frame, "ESP32-P4 NEURAL VISION", (30, 223), cv2.FONT_HERSHEY_SIMPLEX, 0.44, c2, 1, cv2.LINE_AA)

        bar_w = int(180 * ease_in_out((p - 0.28) / 0.56))
        cv2.rectangle(frame, (30, 231), (210, 235), (50, 55, 70), -1)
        if bar_w > 0:
            cv2.rectangle(frame, (30, 231), (30 + bar_w, 235), (212, 245, 0), -1)

    return frame


def render_story_frame(idx: int, total: int, bank: FighterSignatureBank) -> np.ndarray:
    """Render frame `idx` (0..total-1) of the 3-act Fighter Elbow-Strike -> AIcam Boot Movie."""
    W = H = 240

    # Define act boundaries (scaled proportionally if total != 112)
    f_strike_start = int(round(total * 44 / 112.0))   # 44: elbow strike begins
    f_impact = int(round(total * 54 / 112.0))         # 54: elbow smashes radar!
    f_act3_start = int(round(total * 68 / 112.0))     # 68: neural core & optical HUD

    # =========================================================================
    # ACT I & II-A: Fighter Signature Approaching -> Close-Range Elbow Strike
    # =========================================================================
    if idx < f_impact:
        frame = np.zeros((H, W, 3), dtype=np.uint8)
        frame[:, :] = (14, 10, 6)

        if idx < f_strike_start:
            # Approaching phase: 360.mp4 frames #6 -> #51
            u = idx / max(1, f_strike_start - 1)
            src_f = 6.0 + u * 45.0
            # Smooth exponential approach: far (0.36 @ 3.2m) -> close guard (1.22 @ 0.32m)
            approach = ease_in_out(u)
            scale = 0.36 + 0.86 * (approach ** 1.15)
            # As fighter grows larger than screen, smoothly shift anchor toward chest/head/fists
            anchor_y = 0.48 - 0.22 * ease_in_out((u - 0.35) / 0.65)
            dist_m = 3.20 - 2.88 * approach
            alert = ease_in_cubic((u - 0.55) / 0.45)
            x_shift = 0
        else:
            # Elbow strike phase: 360.mp4 frames #51 -> #58 (horizontal Muay Thai elbow slash!)
            u_s = (idx - f_strike_start) / max(1, f_impact - f_strike_start)
            src_f = 51.0 + u_s * 7.0
            scale = 1.22 + 0.28 * ease_out_cubic(u_s)
            anchor_y = 0.26 - 0.03 * u_s
            dist_m = max(0.05, 0.32 * (1.0 - u_s))
            alert = 1.0
            x_shift = int(round(8.0 * ease_in_cubic(u_s)))

        sweep_deg = (idx * 17.0) % 360.0
        frame = draw_radar_hud(frame, idx, dist_m=dist_m, alert=alert, sweep_deg=sweep_deg, alpha=0.85, show_text=False)

        luma, mask = bank.sample(src_f)
        frame, bbox = composite_fighter_signature(
            frame, luma, mask,
            scale=scale, anchor_y_ratio=anchor_y,
            alert=alert, scan_phase=idx / 24.0,
            opacity=1.0, x_shift=x_shift,
        )
        # Overlay translucent foreground 60GHz radar glass screen right IN FRONT of the fighter!
        frame = draw_radar_hud(frame, idx, dist_m=dist_m, alert=alert, sweep_deg=sweep_deg, alpha=0.42, show_text=True)
        draw_target_reticle(frame, bbox, alert=alert)

        # Blazing kinetic elbow motion-arc during final 6 frames before impact!
        if idx >= f_impact - 6:
            ep = (idx - (f_impact - 6)) / 6.0
            arc_layer = frame.copy()
            span = int(20 + 85 * ep)
            cv2.ellipse(arc_layer, (118, 108), (58, 26), -8, 185, 185 + span, (80, 240, 255), 4, cv2.LINE_AA)
            cv2.ellipse(arc_layer, (118, 108), (58, 26), -8, 200, 185 + span, (255, 255, 255), 2, cv2.LINE_AA)
            frame = cv2.addWeighted(arc_layer, 0.78 * ep, frame, 1.0 - 0.78 * ep, 0)

    # =========================================================================
    # ACT II-B: IMPACT! Radar Shatters & Explodes into Shards
    # =========================================================================
    elif idx < f_act3_start + 8:
        dt = idx - f_impact  # frames since impact (0..21)
        shatter_p = dt / float(max(1, (f_act3_start + 8) - f_impact))

        # Base frame: transition into Act III emerging beneath the exploding radar after f_act3_start
        if idx >= f_act3_start:
            frame = render_act3_neural_eye(idx - f_act3_start, total - f_act3_start)
        else:
            frame = np.zeros((H, W, 3), dtype=np.uint8)
            frame[:, :] = (16, 11, 8)

        ix, iy = 132, 104

        # Fighter follow-through silhouette dissipating in the blast (first 9 frames post-impact)
        if dt < 10:
            f_op = max(0.0, 1.0 - dt / 9.5)
            luma, mask = bank.sample(min(63.5, 58.0 + dt * 0.55))
            frame, _ = composite_fighter_signature(
                frame, luma, mask,
                scale=1.50 + dt * 0.02, anchor_y_ratio=0.23,
                alert=1.0, scan_phase=idx / 24.0,
                opacity=f_op * 0.85, x_shift=8 + dt,
            )

        # Frame 0..3 of impact: spiderweb glass cracks across the frozen radar + blinding shockwave
        if dt <= 4:
            crack_alpha = 1.0 - dt / 5.0
            crack_layer = draw_radar_hud(
                frame.copy(), idx, dist_m=0.0, alert=1.0,
                sweep_deg=(f_impact * 17.0) % 360.0, alpha=0.85, show_text=False,
            )
            for pts in CRACKS:
                n_seg = min(len(pts), 3 + dt * 2)
                for s in range(n_seg - 1):
                    thick = 2 if s < 2 else 1
                    cv2.line(crack_layer, pts[s], pts[s + 1], (235, 255, 255), thick, cv2.LINE_AA)
            frame = cv2.addWeighted(crack_layer, crack_alpha, frame, 1.0 - crack_alpha, 0)

        # Expanding kinetic shockwave rings
        if dt < 11:
            r_shock = int(10 + dt * 15)
            sw_a = max(0.0, 1.0 - dt / 10.5)
            sw_layer = frame.copy()
            cv2.circle(sw_layer, (ix, iy), r_shock, (140, 245, 255), max(1, int(4 * sw_a)), cv2.LINE_AA)
            cv2.circle(sw_layer, (ix, iy), max(2, r_shock - 10), (255, 245, 120), 1, cv2.LINE_AA)
            frame = cv2.addWeighted(sw_layer, sw_a, frame, 1.0 - sw_a, 0)

        # Flying shattered radar glass/HUD polygonal shards & sparks
        shard_alpha = clamp01(1.18 - shatter_p * 1.22)
        if shard_alpha > 0.02:
            sh_layer = frame.copy()
            for sh in SHARDS:
                px = sh["x"] + sh["vx"] * dt
                py = sh["y"] + sh["vy"] * dt + 0.14 * (dt ** 2)
                if -24 <= px <= W + 24 and -24 <= py <= H + 24:
                    ang = sh["spin"] * dt
                    ca, sa = math.cos(ang), math.sin(ang)
                    poly = []
                    for vx, vy in sh["verts"]:
                        rx = px + vx * ca - vy * sa
                        ry = py + vx * sa + vy * ca
                        poly.append([int(round(rx)), int(round(ry))])
                    pts_arr = np.array(poly, dtype=np.int32)
                    fill_c = (45, 130, 210) if sh["hot"] else (85, 110, 25)
                    edge_c = (150, 245, 255) if sh["hot"] else (235, 250, 85)
                    cv2.fillConvexPoly(sh_layer, pts_arr, fill_c, cv2.LINE_AA)
                    cv2.polylines(sh_layer, [pts_arr], True, edge_c, 1, cv2.LINE_AA)
            frame = cv2.addWeighted(sh_layer, shard_alpha, frame, 1.0 - shard_alpha, 0)

        # Impact flash on frame 0..1 + chromatic RGB glitch scanlines + "RADAR DESTROYED" alert
        if dt == 0:
            flash = np.full_like(frame, 255)
            cv2.circle(flash, (ix, iy), 70, (220, 255, 255), -1)
            frame = cv2.addWeighted(flash, 0.72, frame, 0.28, 0)
        elif dt == 1:
            flash = np.full_like(frame, 240)
            frame = cv2.addWeighted(flash, 0.30, frame, 0.70, 0)

        if 1 <= dt <= 9:
            # Horizontal RGB glitch shift slices
            shift = max(1, (10 - dt) // 2)
            for gy in (42, 96, 148, 192):
                y_end = min(H, gy + 10)
                frame[gy:y_end, shift:, 2] = frame[gy:y_end, :-shift, 2]
                frame[gy:y_end, :-shift, 0] = frame[gy:y_end, shift:, 0]
            if dt % 2 == 1 or dt < 6:
                cv2.putText(frame, "RADAR DESTROYED", (34, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (70, 230, 255), 2, cv2.LINE_AA)

    # =========================================================================
    # ACT III: Clean 3D AIcam Neural Core + Cybernetic P4-EYE Boot Movie
    # =========================================================================
    else:
        frame = render_act3_neural_eye(idx - f_act3_start, total - f_act3_start)

    # Smooth fade-in (first 5 frames) and fade-out (last 7 frames)
    fade = 1.0
    if idx < 5:
        fade = (idx + 1) / 5.0
    elif idx > total - 8:
        fade = max(0.0, (total - 1 - idx) / 7.0)
    if fade < 0.999:
        frame = (frame.astype(np.float32) * fade).astype(np.uint8)

    return frame


def generate_builtin(out_path: str, frames: int = 112, quality: int = 78) -> None:
    bank = FighterSignatureBank(SIGNATURE_NPZ)
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    total_bytes = 0
    max_frame_bytes = 0
    with open(out_path, "wb") as f:
        for i in range(frames):
            bgr = render_story_frame(i, frames, bank)
            jpg = encode_baseline_jpeg(bgr, quality=quality)
            f.write(jpg)
            total_bytes += len(jpg)
            if len(jpg) > max_frame_bytes:
                max_frame_bytes = len(jpg)
    print(
        f"Generated {out_path}: {frames} frames (240x240 @ 24fps = {frames / 24.0:.2f}s), "
        f"{total_bytes / 1024:.1f} KB (avg {total_bytes / frames / 1024:.1f} KB/frame, max {max_frame_bytes / 1024:.1f} KB)"
    )


def convert_video(in_path: str, out_path: str, fps: int = 24, max_sec: float = 4.0, quality: int = 78) -> None:
    if not os.path.isfile(in_path):
        sys.exit(f"Input file not found: {in_path}")
    cap = cv2.VideoCapture(in_path)
    if not cap.isOpened():
        sys.exit(f"Failed to open video: {in_path}")

    src_fps = cap.get(cv2.CAP_PROP_FPS) or 24.0
    step = max(1, int(round(src_fps / fps)))
    max_frames = int(fps * max_sec)
    written = 0
    total_bytes = 0
    idx = 0

    with open(out_path, "wb") as f:
        while written < max_frames:
            ok, frame = cap.read()
            if not ok:
                break
            if idx % step == 0:
                h, w = frame.shape[:2]
                side = min(w, h)
                x0 = (w - side) // 2
                y0 = (h - side) // 2
                crop = frame[y0:y0 + side, x0:x0 + side]
                sq = cv2.resize(crop, (240, 240), interpolation=cv2.INTER_AREA)
                jpg = encode_baseline_jpeg(sq, quality=quality)
                f.write(jpg)
                total_bytes += len(jpg)
                written += 1
            idx += 1
    cap.release()
    print(f"Converted {in_path} -> {out_path}: {written} frames @ ~{fps}fps, {total_bytes / 1024:.1f} KB")


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate or convert a 240x240 MJPEG boot movie for AIcam ESP32-P4-EYE")
    ap.add_argument("--input", "-i", help="Optional input video (.mp4/.gif/.avi) to convert instead of generating")
    ap.add_argument("--output", "-o", default="main/boot_movie.mjpeg", help="Output MJPEG file path")
    ap.add_argument("--frames", type=int, default=112, help="Frame count for generated animation (default 112 @ 24fps)")
    ap.add_argument("--fps", type=int, default=24, help="Target FPS when converting input video")
    ap.add_argument("--max-sec", type=float, default=4.5, help="Max duration in seconds when converting input video")
    ap.add_argument("--quality", type=int, default=78, help="JPEG quality 1..95 (default 78)")
    args = ap.parse_args()

    if args.input:
        convert_video(args.input, args.output, fps=args.fps, max_sec=args.max_sec, quality=args.quality)
    else:
        generate_builtin(args.output, frames=args.frames, quality=args.quality)


if __name__ == "__main__":
    main()
