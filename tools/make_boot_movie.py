#!/usr/bin/env python3
"""
Generate the built-in 240x240 cybernetic P4-EYE boot movie (main/boot_movie.mjpeg)
or convert any MP4/MOV/GIF/AVI into an ESP32-P4 hardware-JPEG-compatible MJPEG file
for /sdcard/boot.mjpeg or /spiffs/boot.mjpeg.

Usage:
  python3 tools/make_boot_movie.py                         # Generate built-in boot_movie.mjpeg
  python3 tools/make_boot_movie.py --input clip.mp4 --output boot.mjpeg --fps 24 --max-sec 5
"""

import argparse
import math
import os
import subprocess
import sys
import tempfile

import cv2
import numpy as np


def ease_out_cubic(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return 1.0 - (1.0 - t) ** 3


def ease_in_out(t: float) -> float:
    t = max(0.0, min(1.0, t))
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


def render_cyber_eye_frame(idx: int, total: int) -> np.ndarray:
    """Render one crisp 240x240 BGR frame of the cybernetic P4-EYE iris boot movie."""
    W = H = 240
    cx, cy = 120, 108
    p = idx / max(1, total - 1)

    # Precomputed normalized coordinate grid
    yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
    dx = xx - cx
    dy = yy - cy
    dist = np.sqrt(dx * dx + dy * dy)
    angle = np.arctan2(dy, dx)

    # Deep obsidian space background with radial cyan/indigo ambient glow
    glow_strength = ease_out_cubic(min(1.0, p / 0.35))
    bg_glow = np.exp(-(dist * dist) / (2.0 * (58.0 + 30.0 * glow_strength) ** 2))
    img = np.zeros((H, W, 3), dtype=np.float32)
    img[:, :, 0] = 18.0 + 95.0 * bg_glow * glow_strength   # B
    img[:, :, 1] = 10.0 + 65.0 * bg_glow * glow_strength   # G
    img[:, :, 2] = 6.0  + 20.0 * bg_glow * glow_strength   # R

    # Subtle radial telemetry grid rings
    for r0 in (44, 70, 96):
        ring = np.exp(-((dist - r0) ** 2) / 1.8)
        img[:, :, 0] += 32.0 * ring * glow_strength
        img[:, :, 1] += 42.0 * ring * glow_strength

    # Animated iris energy fibers (visible as aperture opens from p=0.18..0.85)
    iris_open = ease_in_out((p - 0.16) / 0.36)
    iris_r_outer = 62.0 * iris_open
    iris_r_inner = 20.0 * iris_open + 5.0 * math.sin(p * math.pi * 4.0) * iris_open
    if iris_open > 0.02:
        spin = p * 4.2
        fibers = 0.5 + 0.5 * np.sin(angle * 24.0 + spin * 3.0 + dist * 0.14)
        fibers2 = 0.5 + 0.5 * np.cos(angle * 12.0 - spin * 2.0 - dist * 0.09)
        iris_band = ((dist >= iris_r_inner) & (dist <= iris_r_outer)).astype(np.float32)
        radial_env = np.clip(1.0 - np.abs(dist - (iris_r_inner + iris_r_outer) * 0.5) / max(1.0, (iris_r_outer - iris_r_inner) * 0.52), 0.0, 1.0)
        energy = iris_band * (0.35 + 0.65 * fibers * 0.7 + 0.3 * fibers2) * (0.35 + 0.65 * radial_env)

        # Neon cyan-teal outer + golden-amber inner flare
        inner_blend = np.clip(1.0 - (dist - iris_r_inner) / max(1.0, iris_r_outer - iris_r_inner), 0.0, 1.0) ** 2
        img[:, :, 0] += (220.0 * (1.0 - 0.5 * inner_blend)) * energy   # B
        img[:, :, 1] += (245.0 * (0.85 + 0.15 * inner_blend)) * energy  # G
        img[:, :, 2] += (40.0 + 215.0 * inner_blend) * energy           # R

        # Crisp dark pupil core + specular optical highlight
        pupil = (dist < iris_r_inner).astype(np.float32)
        img *= (1.0 - 0.92 * pupil[:, :, None])
        spec_d = np.sqrt((xx - (cx - 11)) ** 2 + (yy - (cy - 11)) ** 2)
        spec = np.exp(-(spec_d * spec_d) / 18.0) * iris_open
        img[:, :, 0] += 255.0 * spec
        img[:, :, 1] += 255.0 * spec
        img[:, :, 2] += 255.0 * spec

        # Outer luminous rim
        rim = np.exp(-((dist - iris_r_outer) ** 2) / 3.5) * iris_open
        img[:, :, 0] += 255.0 * rim
        img[:, :, 1] += 245.0 * rim
        img[:, :, 2] += 90.0 * rim

    frame = np.clip(img, 0, 255).astype(np.uint8)

    # Mechanical 8-blade cybernetic shutter iris opening smoothly (p=0.05..0.52)
    blade_close = 1.0 - ease_out_cubic((p - 0.08) / 0.42)
    if blade_close > 0.01:
        r_ap = int(4 + 72 * (1.0 - blade_close))
        overlay = frame.copy()
        num_blades = 8
        rot = p * 1.4
        for b in range(num_blades):
            a0 = rot + b * (2.0 * math.pi / num_blades)
            a1 = a0 + (2.0 * math.pi / num_blades) * 0.96
            p0 = (int(cx + r_ap * math.cos(a0)), int(cy + r_ap * math.sin(a0)))
            p1 = (int(cx + 95 * math.cos(a0 + 0.35)), int(cy + 95 * math.sin(a0 + 0.35)))
            p2 = (int(cx + 95 * math.cos(a1 + 0.35)), int(cy + 95 * math.sin(a1 + 0.35)))
            p3 = (int(cx + r_ap * math.cos(a1)), int(cy + r_ap * math.sin(a1)))
            pts = np.array([p0, p1, p2, p3], dtype=np.int32)
            cv2.fillConvexPoly(overlay, pts, (28, 22, 16), cv2.LINE_AA)
            cv2.polylines(overlay, [pts], True, (215, 200, 45), 1, cv2.LINE_AA)
        alpha = min(0.92, blade_close * 1.15)
        frame = cv2.addWeighted(overlay, alpha, frame, 1.0 - alpha, 0)

    # Spinning precision reticle arcs + focus brackets
    if p > 0.12:
        ret_a = min(1.0, (p - 0.12) / 0.25)
        ang_deg = int(p * 320)
        col_cyan = (int(220 * ret_a), int(245 * ret_a), int(30 * ret_a))
        col_teal = (int(160 * ret_a), int(185 * ret_a), int(25 * ret_a))
        cv2.ellipse(frame, (cx, cy), (74, 74), ang_deg, 0, 55, col_cyan, 2, cv2.LINE_AA)
        cv2.ellipse(frame, (cx, cy), (74, 74), ang_deg + 180, 0, 55, col_cyan, 2, cv2.LINE_AA)
        cv2.ellipse(frame, (cx, cy), (82, 82), -ang_deg * 1.3, 20, 95, col_teal, 1, cv2.LINE_AA)
        cv2.ellipse(frame, (cx, cy), (82, 82), -ang_deg * 1.3 + 180, 20, 95, col_teal, 1, cv2.LINE_AA)

        # 4 corner focus lock brackets converging inward
        lock = ease_out_cubic((p - 0.38) / 0.25)
        pad = int(26 + 22 * (1.0 - lock))
        blen = 14
        bcol = (240, 245, 60) if lock > 0.85 else (170, 190, 40)
        for sx, sy in ((pad, pad - 10), (W - pad, pad - 10), (pad, H - pad - 24), (W - pad, H - pad - 24)):
            dx_s = blen if sx < cx else -blen
            dy_s = blen if sy < cy else -blen
            cv2.line(frame, (sx, sy), (sx + dx_s, sy), bcol, 2, cv2.LINE_AA)
            cv2.line(frame, (sx, sy), (sx, sy + dy_s), bcol, 2, cv2.LINE_AA)

    # Horizontal optical scanline sweep during focus lock (p=0.45..0.72)
    if 0.44 < p < 0.74:
        sp = (p - 0.44) / 0.30
        sy = int(24 + sp * 168)
        cv2.line(frame, (18, sy), (W - 18, sy), (245, 255, 140), 1, cv2.LINE_AA)

    # Crisp bottom typography: ESP32-P4-EYE / MaixOS
    if p > 0.48:
        ta = ease_out_cubic((p - 0.48) / 0.22)
        c1 = (int(235 * ta), int(250 * ta), int(255 * ta))
        c2 = (int(212 * ta), int(245 * ta), int(0 * ta))
        cv2.putText(frame, "ESP32-P4-EYE", (44, 204), cv2.FONT_HERSHEY_SIMPLEX, 0.68, c1, 2, cv2.LINE_AA)
        cv2.putText(frame, "MaixOS VISION", (62, 224), cv2.FONT_HERSHEY_SIMPLEX, 0.48, c2, 1, cv2.LINE_AA)

        # Slim cyan boot progress bar at very bottom
        bar_w = int(180 * ease_in_out((p - 0.48) / 0.42))
        cv2.rectangle(frame, (30, 231), (210, 235), (50, 55, 70), -1)
        if bar_w > 0:
            cv2.rectangle(frame, (30, 231), (30 + bar_w, 235), (212, 245, 0), -1)

    # Smooth fade-in (first 6 frames) and fade-out (last 8 frames)
    fade = 1.0
    if idx < 6:
        fade = idx / 6.0
    elif idx > total - 9:
        fade = max(0.0, (total - 1 - idx) / 8.0)
    if fade < 0.999:
        frame = (frame.astype(np.float32) * fade).astype(np.uint8)

    return frame


def generate_builtin(out_path: str, frames: int = 64, quality: int = 78) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    total_bytes = 0
    with open(out_path, "wb") as f:
        for i in range(frames):
            bgr = render_cyber_eye_frame(i, frames)
            jpg = encode_baseline_jpeg(bgr, quality=quality)
            f.write(jpg)
            total_bytes += len(jpg)
    print(f"Generated {out_path}: {frames} frames (240x240), {total_bytes / 1024:.1f} KB "
          f"(avg {total_bytes / frames / 1024:.1f} KB/frame)")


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
    ap = argparse.ArgumentParser(description="Generate or convert a 240x240 MJPEG boot movie for ESP32-P4-EYE")
    ap.add_argument("--input", "-i", help="Optional input video (.mp4/.gif/.avi) to convert instead of generating")
    ap.add_argument("--output", "-o", default="main/boot_movie.mjpeg", help="Output MJPEG file path")
    ap.add_argument("--frames", type=int, default=64, help="Frame count for generated animation (default 64 @ 24fps)")
    ap.add_argument("--fps", type=int, default=24, help="Target FPS when converting input video")
    ap.add_argument("--max-sec", type=float, default=4.0, help="Max duration in seconds when converting input video")
    ap.add_argument("--quality", type=int, default=78, help="JPEG quality 1..95 (default 78)")
    args = ap.parse_args()

    if args.input:
        convert_video(args.input, args.output, fps=args.fps, max_sec=args.max_sec, quality=args.quality)
    else:
        generate_builtin(args.output, frames=args.frames, quality=args.quality)


if __name__ == "__main__":
    main()
