#!/usr/bin/env python3
"""
Generate the built-in 240x240 @ 24fps AIcam ESP32-P4-EYE boot movie (main/boot_movie.mjpeg)
or convert any MP4/MOV/GIF/AVI into an ESP32-P4 hardware-JPEG-compatible MJPEG file
for /sdcard/boot.mjpeg or /spiffs/boot.mjpeg.

Built-in 4-Act Cinematic Sequence (144 frames @ 24fps = 6.00s):
  - Act I   (0..37)   : Swirling 3D LiDAR/SfM point-cloud nebula & laser scanline
                        coalesce in 3D space to construct the Fighter on the left while
                        a giant dystopian corporate skyscraper ("BIG AI CORP") looms on the right.
  - Act II  (38..61)  : The Fighter coils and launches into a full 360-degree airborne
                        Tornado Kick (extracted from 360.mp4), swirling with vortex particles
                        as his kicking foot ignites like an armed thermobaric plasma bomb.
  - Act III (62..91)  : BOMB-FOOT DETONATION! The tornado kick slams into the "BIG AI CORP"
                        megatower — blasting the sign & skyscraper apart into burning Voronoi
                        structural chunks, shockwaves, fireballs, and flying debris.
  - Act IV  (92..143) : As the corporate monolith burns away into embers, the camera zooms
                        straight onto the Fighter's sculpted bare chest where the rebel emblem
                        is emblazoned with an Anarchy-A:
                            (A)Ireka.one
                            we help you break free

Usage:
  python3 tools/make_boot_movie.py                         # Generate built-in main/boot_movie.mjpeg
  python3 tools/make_boot_movie.py --preview out.mp4       # Also export an H.264/MP4 preview
  python3 tools/make_boot_movie.py --input clip.mp4 --output boot.mjpeg --fps 24 --max-sec 5
"""

import argparse
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

try:
    from PIL import Image, ImageDraw, ImageFont
    HAS_PIL = True
except Exception:
    HAS_PIL = False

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


def ease_out_quint(t: float) -> float:
    t = clamp01(t)
    return 1.0 - (1.0 - t) ** 5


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


def _load_font(size: int, bold: bool = True):
    if not HAS_PIL:
        return None
    candidates = (
        [
            "/system/fonts/DroidSans-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
            "/system/fonts/Roboto-Regular.ttf",
        ]
        if bold
        else [
            "/system/fonts/Roboto-Regular.ttf",
            "/system/fonts/DroidSans-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        ]
    )
    for p in candidates:
        if os.path.isfile(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


class FighterSignatureBank:
    """Pre-segmented fighter luma + masks (#4..#119) & native-1080p hero chest cutout from 360.mp4."""

    def __init__(self, npz_path: Path = SIGNATURE_NPZ):
        if not npz_path.is_file():
            raise FileNotFoundError(f"Missing fighter signature bank: {npz_path}")
        data = np.load(str(npz_path))
        self.indices = data["indices"]       # [4..119]
        self.bboxes = data["bboxes"]         # (N, 4) in 1080x1920 coords
        self.luma = data["luma"]             # (N, 280, 160) uint8
        self.mask = data["mask"]             # (N, 280, 160) uint8
        self.hero_bgr = data["hero_bgr"] if "hero_bgr" in data else None
        self.hero_mask = data["hero_mask"] if "hero_mask" in data else None

    def sample(self, src_frame_float: float):
        """Interpolate fighter luma, alpha mask [0..1], and 1080p bbox at source frame index."""
        pos = float(np.clip(src_frame_float - float(self.indices[0]), 0.0, len(self.indices) - 1.001))
        i0 = int(math.floor(pos))
        i1 = min(len(self.indices) - 1, i0 + 1)
        frac = pos - i0
        if frac < 1e-3 or i0 == i1:
            return (
                self.luma[i0].astype(np.float32),
                self.mask[i0].astype(np.float32) / 255.0,
                self.bboxes[i0].astype(np.float32),
            )
        l = (1.0 - frac) * self.luma[i0].astype(np.float32) + frac * self.luma[i1].astype(np.float32)
        m = ((1.0 - frac) * self.mask[i0].astype(np.float32) + frac * self.mask[i1].astype(np.float32)) / 255.0
        bb = (1.0 - frac) * self.bboxes[i0].astype(np.float32) + frac * self.bboxes[i1].astype(np.float32)
        return l, m, bb


class PointCloudFighterRig:
    """3D LiDAR / SfM particle nebula that swirls and converges onto the fighter's anatomy."""

    def __init__(self, bank: FighterSignatureBank, n_points: int = 1550, seed: int = 77):
        rng = np.random.default_rng(seed)
        luma, mask, _ = bank.sample(21.0)
        H, W = mask.shape  # 280 x 160

        # Weight sampling toward anatomical edges & muscle highlights so point-cloud looks sculptural
        m_u8 = (mask * 255.0).astype(np.uint8)
        edge = cv2.morphologyEx(m_u8, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)).astype(np.float32) / 255.0
        gx = cv2.Sobel(luma, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(luma, cv2.CV_32F, 0, 1, ksize=3)
        grad = np.clip(np.hypot(gx, gy) / 220.0, 0.0, 1.0)
        weights = (mask > 0.35).astype(np.float32) * (0.28 + 1.35 * edge + 0.95 * grad + 0.35 * (luma / 255.0))
        flat_w = weights.ravel()
        flat_w /= flat_w.sum()

        chosen = rng.choice(H * W, size=n_points, replace=False, p=flat_w)
        py, px = np.unravel_index(chosen, (H, W))

        # Normalized body coords in [0..1] x [0..1]
        self.u = (px + rng.uniform(-0.35, 0.35, size=n_points)).astype(np.float32) / float(W)
        self.v = (py + rng.uniform(-0.35, 0.35, size=n_points)).astype(np.float32) / float(H)
        self.intensity = np.clip(luma[py, px] / 255.0 * 0.75 + edge[py, px] * 0.55, 0.25, 1.0).astype(np.float32)
        self.is_rim = (edge[py, px] > 0.25)

        # Initial 3D swirling nebula coordinates (cylindrical helix around center of screen)
        self.theta0 = rng.uniform(0.0, 2.0 * math.pi, size=n_points).astype(np.float32)
        self.rad0 = rng.uniform(22.0, 138.0, size=n_points).astype(np.float32)
        self.y0 = rng.uniform(-18.0, 245.0, size=n_points).astype(np.float32)
        self.z0 = rng.uniform(-1.0, 1.0, size=n_points).astype(np.float32)
        self.omega = rng.uniform(2.4, 5.2, size=n_points).astype(np.float32) * rng.choice([-1.0, 1.0], size=n_points)
        self.delay = np.clip(self.v * 0.28 + rng.uniform(0.0, 0.14, size=n_points), 0.0, 0.38).astype(np.float32)

    def render(
        self,
        canvas: np.ndarray,
        p_global: float,
        target_x0: float,
        target_y0: float,
        target_w: float,
        target_h: float,
        fade_alpha: float = 1.0,
    ) -> np.ndarray:
        """Render swirling 3D point-cloud particles converging into the fighter silhouette."""
        if fade_alpha <= 0.01:
            return canvas
        H, W = canvas.shape[:2]
        out = canvas.astype(np.float32)

        # Per-particle convergence progress [0..1]
        loc_t = np.clip((p_global - self.delay) / (1.0 - self.delay + 1e-5), 0.0, 1.0)
        c = loc_t * loc_t * (3.0 - 2.0 * loc_t)  # vectorized smoothstep

        # Swirling 3D vortex positions
        ang = self.theta0 + (1.0 - c) * self.omega * 1.45
        r_cur = self.rad0 * (1.0 - c)
        neb_x = 112.0 + r_cur * np.cos(ang)
        neb_y = self.y0 + 18.0 * (1.0 - c) * np.sin(ang * 0.7)
        neb_z = self.z0 * (1.0 - c)

        # Target body positions on screen
        tx = target_x0 + self.u * target_w
        ty = target_y0 + self.v * target_h

        px = neb_x * (1.0 - c) + tx * c
        py = neb_y * (1.0 - c) + ty * c
        pz = neb_z

        ix = np.round(px).astype(np.int32)
        iy = np.round(py).astype(np.int32)
        valid = (ix >= 1) & (ix < W - 1) & (iy >= 1) & (iy < H - 1)

        ix_v = ix[valid]
        iy_v = iy[valid]
        int_v = self.intensity[valid]
        c_v = c[valid]
        z_v = pz[valid]
        rim_v = self.is_rim[valid]

        # Depth brightness & palette (electric cyan -> bright white-teal on rims, warm gold sparks in nebula)
        depth_b = np.clip(0.85 + 0.35 * z_v, 0.45, 1.25) * fade_alpha
        b_val = (155.0 + 100.0 * int_v) * depth_b
        g_val = (130.0 + 125.0 * int_v) * depth_b
        r_val = (25.0 + 175.0 * (1.0 - c_v) * 0.5 + 145.0 * rim_v.astype(np.float32) * c_v) * depth_b

        # Splat crisp center pixel + soft 4-neighbor glow halo for prominent foreground/rim points
        np.add.at(out[:, :, 0], (iy_v, ix_v), b_val)
        np.add.at(out[:, :, 1], (iy_v, ix_v), g_val)
        np.add.at(out[:, :, 2], (iy_v, ix_v), r_val)

        halo = (z_v > 0.15) | rim_v
        if np.any(halo):
            hx, hy = ix_v[halo], iy_v[halo]
            hb, hg, hr = b_val[halo] * 0.28, g_val[halo] * 0.28, r_val[halo] * 0.24
            for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                np.add.at(out[:, :, 0], (hy + dy, hx + dx), hb)
                np.add.at(out[:, :, 1], (hy + dy, hx + dx), hg)
                np.add.at(out[:, :, 2], (hy + dy, hx + dx), hr)

        return np.clip(out, 0, 255).astype(np.uint8)


class BigAiCorpBuilding:
    """
    Giant dystopian tech megatower ('BIG AI CORP') pre-rendered as a high-detail sprite
    and pre-fractured into 38 textured rigid-body Voronoi chunks for bomb-kick destruction!
    """

    def __init__(self, seed: int = 1337):
        # Sprite canvas occupies screen box x in [126..238] (W=112), y in [6..214] (H=208)
        self.sx0 = 126
        self.sy0 = 6
        self.sw = 112
        self.sh = 208
        self.sprite_bgr, self.sprite_alpha = self._build_skyscraper_sprite()
        self.chunks, self.debris = self._build_voronoi_fracture(seed=seed)

    def _build_skyscraper_sprite(self):
        W, H = self.sw, self.sh
        # Render at 2x supersampling (224 x 416) for razor-sharp "BIG AI CORP" sign & windows
        W2, H2 = W * 2, H * 2
        img = np.zeros((H2, W2, 3), dtype=np.uint8)
        alpha = np.zeros((H2, W2), dtype=np.uint8)

        # Architectural tiers of the monolithic Big AI Corp headquarters
        # 1. Spire / surveillance antenna
        cv2.rectangle(img, (108, 4), (114, 38), (95, 100, 125), -1)
        cv2.rectangle(alpha, (108, 4), (114, 38), 255, -1)
        cv2.circle(img, (111, 6), 5, (40, 40, 255), -1, cv2.LINE_AA)
        cv2.circle(alpha, (111, 6), 6, 255, -1, cv2.LINE_AA)

        # 2. Upper command crown
        crown_pts = np.array([[42, 36], [182, 36], [196, 68], [26, 68]], dtype=np.int32)
        cv2.fillConvexPoly(img, crown_pts, (36, 32, 42), cv2.LINE_AA)
        cv2.fillConvexPoly(alpha, crown_pts, 255, cv2.LINE_AA)
        cv2.polylines(img, [crown_pts], True, (85, 85, 115), 2, cv2.LINE_AA)

        # All-seeing corporate surveillance red eye inside crown
        cv2.ellipse(img, (111, 52), (24, 9), 0, 0, 360, (25, 25, 95), -1, cv2.LINE_AA)
        cv2.ellipse(img, (111, 52), (24, 9), 0, 0, 360, (60, 75, 235), 2, cv2.LINE_AA)
        cv2.circle(img, (111, 52), 6, (50, 70, 255), -1, cv2.LINE_AA)
        cv2.circle(img, (111, 52), 2, (220, 240, 255), -1, cv2.LINE_AA)

        # 3. Main brutalist obsidian skyscraper shaft
        cv2.rectangle(img, (20, 68), (204, 412), (26, 24, 32), -1)
        cv2.rectangle(alpha, (20, 68), (204, 412), 255, -1)
        # Left 3D side bevel (catches cold moonlight / cyber glow) & right dark shadow side
        cv2.rectangle(img, (20, 68), (36, 412), (48, 46, 62), -1)
        cv2.rectangle(img, (186, 68), (204, 412), (16, 14, 20), -1)

        # Heavy steel exo-buttress columns
        for bx in (20, 36, 110, 186, 202):
            cv2.line(img, (bx, 68), (bx, 412), (72, 70, 92), 2)

        # Lit server-rack & corporate office window grid below the billboard (y2 = 166..404)
        rng = np.random.default_rng(99)
        for wy in range(170, 404, 14):
            # Horizontal floor spandrel line
            cv2.line(img, (24, wy - 3), (200, wy - 3), (40, 38, 50), 1)
            for wx in range(42, 180, 16):
                if wx in (106, 110):
                    continue
                lit = rng.random()
                if lit > 0.25:
                    if lit > 0.88:
                        wcol = (60, 75, 215)   # ominous red server alert floor
                    else:
                        v = int(115 + 95 * rng.random())
                        wcol = (v, int(v * 0.82), int(v * 0.62))  # cold corporate steel-blue
                    cv2.rectangle(img, (wx, wy), (wx + 10, wy + 7), wcol, -1)
                else:
                    cv2.rectangle(img, (wx, wy), (wx + 10, wy + 7), (34, 32, 42), -1)

        # 4. HUGE ILLUMINATED CORPORATE BILLBOARD: "BIG AI" / "CORP" (y2 = 74..160, x2 = 10..214)
        cv2.rectangle(img, (8, 74), (216, 160), (16, 14, 24), -1)
        cv2.rectangle(alpha, (8, 74), (216, 160), 255, -1)
        # Glowing neon crimson outer border + inner frame
        cv2.rectangle(img, (8, 74), (216, 160), (45, 55, 245), 4)
        cv2.rectangle(img, (12, 78), (212, 156), (120, 150, 255), 1)

        if HAS_PIL:
            pil_img = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            draw = ImageDraw.Draw(pil_img)
            font_big = _load_font(38, bold=True)
            font_sub = _load_font(36, bold=True)

            for text, y_pos, fnt in (("BIG AI", 77, font_big), ("CORP", 114, font_sub)):
                bb = draw.textbbox((0, 0), text, font=fnt)
                tw = bb[2] - bb[0]
                tx = (W2 - tw) // 2 - bb[0]
                # Red corporate neon halo + crisp bright white-amber core
                for ox, oy in ((-2, 0), (2, 0), (0, -2), (0, 2)):
                    draw.text((tx + ox, y_pos + oy), text, font=fnt, fill=(235, 45, 35))
                draw.text((tx, y_pos), text, font=fnt, fill=(255, 245, 230))
            img = cv2.cvtColor(np.array(pil_img), cv2.COLOR_RGB2BGR)
        else:
            cv2.putText(img, "BIG AI", (22, 112), cv2.FONT_HERSHEY_DUPLEX, 1.35, (40, 50, 245), 5, cv2.LINE_AA)
            cv2.putText(img, "BIG AI", (22, 112), cv2.FONT_HERSHEY_DUPLEX, 1.35, (235, 245, 255), 2, cv2.LINE_AA)
            cv2.putText(img, "CORP", (40, 150), cv2.FONT_HERSHEY_DUPLEX, 1.30, (40, 50, 245), 5, cv2.LINE_AA)
            cv2.putText(img, "CORP", (40, 150), cv2.FONT_HERSHEY_DUPLEX, 1.30, (235, 245, 255), 2, cv2.LINE_AA)

        bgr_1x = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
        alpha_1x = cv2.resize(alpha, (W, H), interpolation=cv2.INTER_AREA)
        return bgr_1x, alpha_1x

    def _build_voronoi_fracture(self, seed: int = 1337):
        """Partition the skyscraper sprite into 38 Voronoi rigid-body chunks around bomb impact (28, 76)."""
        rng = np.random.default_rng(seed)
        W, H = self.sw, self.sh
        # Local impact coordinates inside sprite: screen (154, 82) -> local (28, 76)
        ix_loc, iy_loc = 28.0, 76.0

        # Dense Voronoi seeds near the bomb impact & "BIG AI CORP" sign, larger blocks lower down
        seeds = []
        for _ in range(22):
            ang = rng.uniform(-math.pi * 0.5, math.pi * 0.55)
            r = rng.uniform(6.0, 58.0)
            sx = np.clip(ix_loc + r * math.cos(ang) + rng.uniform(-6, 18), 6, W - 6)
            sy = np.clip(iy_loc + r * math.sin(ang), 8, H - 12)
            seeds.append((sx, sy))
        for _ in range(18):
            seeds.append((rng.uniform(8, W - 8), rng.uniform(10, H - 8)))
        seeds = np.array(seeds, dtype=np.float32)

        yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
        # Add subtle jagged noise to distance metric so fracture lines look like cracked concrete/steel!
        noise = (
            2.6 * np.sin(xx * 0.42 + yy * 0.31)
            + 1.8 * np.cos(xx * 0.77 - yy * 0.53)
        )
        dists = (xx[:, :, None] - seeds[None, None, :, 0]) ** 2 + (yy[:, :, None] - seeds[None, None, :, 1]) ** 2
        dists += (noise[:, :, None] * 12.0)
        cell_ids = np.argmin(dists, axis=2)

        chunks = []
        for cid in range(len(seeds)):
            cell_mask = ((cell_ids == cid) & (self.sprite_alpha > 40)).astype(np.uint8) * 255
            ys, xs = np.where(cell_mask > 0)
            if len(xs) < 14:
                continue
            x0, y0 = int(xs.min()), int(ys.min())
            x1, y1 = int(xs.max()) + 1, int(ys.max()) + 1
            sub_bgr = self.sprite_bgr[y0:y1, x0:x1].copy()
            sub_m = cell_mask[y0:y1, x0:x1].copy()

            # Scorch & highlight fracture rim in glowing molten orange/amber!
            rim = cv2.morphologyEx(sub_m, cv2.MORPH_GRADIENT, np.ones((2, 2), np.uint8)) > 0
            sub_bgr[rim] = np.clip(sub_bgr[rim].astype(np.int32) + np.array([20, 145, 245]), 0, 255).astype(np.uint8)

            cx_loc = 0.5 * (x0 + x1)
            cy_loc = 0.5 * (y0 + y1)
            dx = cx_loc - ix_loc
            dy = cy_loc - iy_loc
            dist = math.hypot(dx, dy) + 1.0

            # Bomb-kick blast physics: massive rightward & radial impulse away from kicking foot!
            blast = 11.5 / (1.0 + dist / 48.0)
            vx = max(2.2, (dx / dist) * blast + rng.uniform(3.2, 7.8))
            vy = (dy / dist) * blast * 0.85 - rng.uniform(1.2, 4.4)
            spin_deg = float(rng.uniform(-16.0, 16.0))
            # Lower tower floors collapse a couple frames after the direct upper-tower detonation
            delay_f = max(0.0, (cy_loc - 125.0) / 30.0) if dist > 68.0 else 0.0

            chunks.append({
                "bgr": sub_bgr,
                "mask": sub_m,
                "cx0": self.sx0 + cx_loc,
                "cy0": self.sy0 + cy_loc,
                "w": x1 - x0,
                "h": y1 - y0,
                "vx": vx,
                "vy": vy,
                "spin": spin_deg,
                "delay": delay_f,
                "dist": dist,
            })

        # 115 high-velocity incandescent bomb sparks, steel splinters & shattered point-cloud embers
        debris = []
        for k in range(115):
            ang = rng.uniform(-math.pi * 0.68, math.pi * 0.68)
            spd = rng.uniform(4.0, 16.5)
            vx = abs(math.cos(ang)) * spd + rng.uniform(1.5, 5.0)
            vy = math.sin(ang) * spd - rng.uniform(0.5, 3.0)
            debris.append({
                "x0": float(self.sx0 + ix_loc + rng.uniform(-6, 22)),
                "y0": float(self.sy0 + iy_loc + rng.uniform(-22, 26)),
                "vx": vx,
                "vy": vy,
                "size": int(rng.choice([1, 2, 2, 3])),
                "kind": int(k % 3),  # 0=white-gold spark, 1=molten orange ember, 2=cyan point-cloud bit
            })
        return chunks, debris

    def draw_intact(self, canvas: np.ndarray, idx: int, flicker_alert: float = 0.0) -> np.ndarray:
        """Composite intact 'BIG AI CORP' skyscraper onto 240x240 frame."""
        H, W = canvas.shape[:2]
        x0, y0 = self.sx0, self.sy0
        x1, y1 = min(W, x0 + self.sw), min(H, y0 + self.sh)
        sw_c, sh_c = x1 - x0, y1 - y0

        spr = self.sprite_bgr[:sh_c, :sw_c].astype(np.float32)
        alp = (self.sprite_alpha[:sh_c, :sw_c].astype(np.float32) / 255.0)[:, :, None]

        # Subtle pulsing red corporate beacon & billboard glow
        pulse = 0.5 + 0.5 * math.sin(idx * 0.45)
        out = canvas.copy().astype(np.float32)

        # Red ominous corporate aura behind the billboard & tower spire
        yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
        bill_glow = np.exp(-(((xx - 182.0) / 52.0) ** 2 + ((yy - 62.0) / 30.0) ** 2)) * (0.28 + 0.14 * pulse)
        out[:, :, 2] += 110.0 * bill_glow
        out[:, :, 1] += 22.0 * bill_glow
        out[:, :, 0] += 28.0 * bill_glow

        roi = out[y0:y1, x0:x1]
        out[y0:y1, x0:x1] = roi * (1.0 - alp) + spr * alp
        res = np.clip(out, 0, 255).astype(np.uint8)

        # Pulsing spire beacon light
        if pulse > 0.35:
            cv2.circle(res, (x0 + 55, y0 + 3), 3, (80, 90, 255), -1, cv2.LINE_AA)
        return res

    def draw_exploding(self, canvas: np.ndarray, dt: float) -> np.ndarray:
        """Render rigid-body Voronoi chunks of 'BIG AI CORP', bomb fireball plumes & shockwaves."""
        H, W = canvas.shape[:2]
        frame = canvas.copy()
        ix, iy = 154, 82  # Bomb-foot detonation epicenter!

        # 1. Frame 0..2: Pre-shatter blinding molten fracture lines across building
        if dt < 1.5:
            frame = self.draw_intact(frame, int(dt))

        # 2. Tumbling textured Voronoi building chunks (with 'BIG AI CORP' letters breaking & flying off!)
        for ch in self.chunks:
            t_eff = max(0.0, dt - ch["delay"])
            cx = ch["cx0"] + ch["vx"] * t_eff
            cy = ch["cy0"] + ch["vy"] * t_eff + 0.34 * (t_eff ** 2)
            ang = ch["spin"] * t_eff

            pad = max(ch["w"], ch["h"]) + 6
            if cx + pad < 0 or cx - pad >= W or cy - pad >= H or cy + pad < 0:
                continue

            bw, bh = ch["w"], ch["h"]
            diag = int(math.ceil(math.hypot(bw, bh))) + 4
            tmp_bgr = np.zeros((diag, diag, 3), dtype=np.uint8)
            tmp_m = np.zeros((diag, diag), dtype=np.uint8)
            ox, oy = (diag - bw) // 2, (diag - bh) // 2
            tmp_bgr[oy:oy + bh, ox:ox + bw] = ch["bgr"]
            tmp_m[oy:oy + bh, ox:ox + bw] = ch["mask"]

            M = cv2.getRotationMatrix2D((diag * 0.5, diag * 0.5), ang, 1.0)
            rot_bgr = cv2.warpAffine(tmp_bgr, M, (diag, diag), flags=cv2.INTER_LINEAR)
            rot_m = cv2.warpAffine(tmp_m, M, (diag, diag), flags=cv2.INTER_LINEAR)

            dx0 = int(round(cx - diag * 0.5))
            dy0 = int(round(cy - diag * 0.5))
            cx0, cy0 = max(0, dx0), max(0, dy0)
            cx1, cy1 = min(W, dx0 + diag), min(H, dy0 + diag)
            if cx1 <= cx0 or cy1 <= cy0:
                continue

            sx0, sy0 = cx0 - dx0, cy0 - dy0
            sx1, sy1 = sx0 + (cx1 - cx0), sy0 + (cy1 - cy0)
            a_patch = (rot_m[sy0:sy1, sx0:sx1].astype(np.float32) / 255.0)[:, :, None]
            b_patch = rot_bgr[sy0:sy1, sx0:sx1].astype(np.float32)
            # Fade chunks slightly only deep into collapse
            fade_c = clamp01(1.35 - dt / 27.0)
            a_patch *= fade_c
            dst_roi = frame[cy0:cy1, cx0:cx1].astype(np.float32)
            frame[cy0:cy1, cx0:cx1] = np.clip(dst_roi * (1.0 - a_patch) + b_patch * a_patch, 0, 255).astype(np.uint8)

        # 3. Rolling volumetric bomb fireball & chain-reaction floor explosions!
        if dt < 25:
            fb_alpha = clamp01(1.15 - dt / 23.0)
            fb_layer = frame.copy()
            # Primary bomb-foot detonation lobes at (154, 82)
            lobes = [
                (0.0, 0.0, 1.0),
                (1.9, -1.1, 0.78),
                (3.0, 0.7, 0.85),
                (1.1, 1.6, 0.70),
            ]
            for vx_l, vy_l, sc in lobes:
                lx = int(ix + vx_l * dt * 1.35)
                ly = int(iy + vy_l * dt * 1.05 - dt * 0.35)
                rad = int((13 + dt * 2.7) * sc)
                if dt > 4:
                    cv2.circle(fb_layer, (lx + 4, ly + 2), int(rad * 1.10), (24, 34, 95), -1, cv2.LINE_AA)
                cv2.circle(fb_layer, (lx, ly), rad, (25, 95, 245), -1, cv2.LINE_AA)
            if dt < 16:
                for vx_l, vy_l, sc in lobes[:3]:
                    lx = int(ix + vx_l * dt * 1.1)
                    ly = int(iy + vy_l * dt * 0.85 - dt * 0.3)
                    rad = max(2, int((10 + dt * 1.9) * sc * (1.0 - dt / 19.0)))
                    cv2.circle(fb_layer, (lx, ly), rad, (55, 200, 255), -1, cv2.LINE_AA)
            if dt < 9:
                core_r = max(3, int((22 - dt * 1.9)))
                cv2.circle(fb_layer, (int(ix + dt * 1.1), iy), core_r, (225, 252, 255), -1, cv2.LINE_AA)

            # Secondary chain-reaction bomb blasts blowing out mid & lower floors of BIG AI CORP!
            for sub_t0, sx_b, sy_b, b_sc in ((3.5, 188, 126, 0.82), (7.0, 176, 168, 0.90)):
                sdt = dt - sub_t0
                if 0.0 <= sdt < 14.0:
                    r_sub = int((10 + sdt * 2.5) * b_sc)
                    cv2.circle(fb_layer, (int(sx_b + sdt * 1.5), sy_b), r_sub, (25, 90, 245), -1, cv2.LINE_AA)
                    if sdt < 9.0:
                        cv2.circle(fb_layer, (int(sx_b + sdt * 1.2), sy_b), max(2, int(r_sub * 0.62)), (75, 215, 255), -1, cv2.LINE_AA)
                    if sdt < 4.0:
                        cv2.circle(fb_layer, (sx_b, sy_b), max(3, int(13 - sdt * 2.2)), (235, 252, 255), -1, cv2.LINE_AA)

            fb_blur = cv2.GaussianBlur(fb_layer, (7, 7), 0)
            frame = cv2.addWeighted(fb_blur, 0.78 * fb_alpha, frame, 1.0 - 0.78 * fb_alpha, 0)

        # 4. Supersonic Mach shockwave rings radiating from the fighter's bomb foot!
        if dt < 13:
            sw_a = clamp01(1.0 - dt / 12.5)
            sw_layer = frame.copy()
            r_mach = int(12 + dt * 17.5)
            cv2.circle(sw_layer, (ix, iy), r_mach, (155, 240, 255), max(1, int(3 * sw_a)), cv2.LINE_AA)
            cv2.circle(sw_layer, (ix, iy), max(3, int(r_mach * 0.72)), (80, 175, 255), 1, cv2.LINE_AA)
            frame = cv2.addWeighted(sw_layer, sw_a * 0.80, frame, 1.0 - sw_a * 0.80, 0)

        # 5. Sleek high-velocity ballistic sparks & flaming embers (letting fractured sign chunks read clearly!)
        for db in self.debris[::2]:
            px = db["x0"] + db["vx"] * dt
            py = db["y0"] + db["vy"] * dt + 0.24 * (dt ** 2)
            if 0 <= px < W and 0 <= py < H:
                if db["kind"] == 0:
                    col = (200, 250, 255)
                elif db["kind"] == 1:
                    col = (40, 155, 255)
                else:
                    col = (240, 230, 70)
                px_prev = int(round(px - db["vx"] * 0.55))
                py_prev = int(round(py - (db["vy"] + 0.48 * dt) * 0.55))
                cv2.line(frame, (px_prev, py_prev), (int(round(px)), int(round(py))), col, 1, cv2.LINE_AA)

        # 6. Detonation frame 0..1 blinding flash
        if dt < 0.5:
            flash = np.full_like(frame, 255)
            cv2.circle(flash, (ix, iy), 85, (210, 248, 255), -1)
            frame = cv2.addWeighted(flash, 0.68, frame, 0.32, 0)
        elif dt < 1.5:
            flash = np.full_like(frame, 245)
            frame = cv2.addWeighted(flash, 0.28, frame, 0.72, 0)

        return frame


def draw_cyber_backdrop(idx: int, horizon_y: int = 196, aftermath: float = 0.0) -> np.ndarray:
    """Render deep cyber-void sky + 3D perspective vector horizon grid + embers."""
    H = W = 240
    yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)

    img = np.zeros((H, W, 3), dtype=np.float32)
    # Atmospheric sky gradient (shifts from cold dystopian indigo -> warm rebel ember glow after blast)
    sky_t = np.clip(yy / float(horizon_y), 0.0, 1.0)
    img[:, :, 0] = (14.0 + 28.0 * sky_t) * (1.0 - 0.35 * aftermath) + 12.0 * aftermath
    img[:, :, 1] = (8.0 + 18.0 * sky_t) + 10.0 * aftermath * sky_t
    img[:, :, 2] = (7.0 + 14.0 * sky_t) + (36.0 * aftermath * (sky_t ** 1.5))

    # Distant background silhouette skyline blocks (subtle depth)
    frame = np.clip(img, 0, 255).astype(np.uint8)
    if horizon_y < 230:
        # 3D perspective floor grid below horizon_y
        grid = frame.copy()
        c_grid = (
            int(75 * (1.0 - 0.4 * aftermath) + 30 * aftermath),
            int(62 * (1.0 - 0.2 * aftermath) + 45 * aftermath),
            int(25 + 75 * aftermath),
        )
        cv2.line(grid, (0, horizon_y), (W, horizon_y), (110, 95, 45 + int(90 * aftermath)), 1, cv2.LINE_AA)
        for gy in (horizon_y + 7, horizon_y + 16, horizon_y + 27, horizon_y + 40):
            if gy < H:
                cv2.line(grid, (0, gy), (W, gy), c_grid, 1, cv2.LINE_AA)
        vp_x = 104
        for vx_off in range(-220, 260, 36):
            cv2.line(grid, (vp_x + vx_off // 5, horizon_y), (vp_x + vx_off, H), c_grid, 1, cv2.LINE_AA)
        frame = cv2.addWeighted(grid, 0.55, frame, 0.45, 0)

    return frame


def composite_fighter(
    canvas: np.ndarray,
    luma_src: np.ndarray,
    mask_src: np.ndarray,
    x0: int,
    y0: int,
    tw: int,
    th: int,
    holo_mix: float,
    fire_rim: float,
    scan_y: int = -1,
    opacity: float = 1.0,
) -> np.ndarray:
    """
    Composite the segmented fighter at (x0, y0, tw, th).
    - `holo_mix` (1.0 -> 0.15): blends from glowing cyan point-cloud hologram into natural muscular skin + cyber rim.
    - `fire_rim` (0.0 -> 1.0): adds blazing orange/amber explosion & bomb-kick rim lighting on the right side!
    - `scan_y`: if >= 0, only reveals solid body above `scan_y` (during Act I LiDAR materialization scan!).
    """
    if opacity <= 0.01 or tw < 8 or th < 8:
        return canvas

    H, W = canvas.shape[:2]
    luma_r = cv2.resize(luma_src, (tw, th), interpolation=cv2.INTER_LINEAR)
    mask_r = cv2.resize(mask_src, (tw, th), interpolation=cv2.INTER_LINEAR)

    cx0, cy0 = max(0, x0), max(0, y0)
    cx1, cy1 = min(W, x0 + tw), min(H, y0 + th)
    if cx1 <= cx0 or cy1 <= cy0:
        return canvas

    sx0, sy0 = cx0 - x0, cy0 - y0
    sx1, sy1 = sx0 + (cx1 - cx0), sy0 + (cy1 - cy0)

    l_roi = np.clip(luma_r[sy0:sy1, sx0:sx1] / 255.0, 0.0, 1.0)
    m_roi = np.clip((mask_r[sy0:sy1, sx0:sx1] - 0.16) / 0.68, 0.0, 1.0)

    if scan_y >= 0:
        yy_screen = np.arange(cy0, cy1, dtype=np.float32)[:, None]
        reveal = np.clip((scan_y - yy_screen + 8.0) / 12.0, 0.0, 1.0)
        m_roi = m_roi * reveal

    m_u8 = (m_roi * 255.0).astype(np.uint8)
    l_u8 = (l_roi * 255.0).astype(np.uint8)
    outer_edge = cv2.morphologyEx(m_u8, cv2.MORPH_GRADIENT, np.ones((2, 2), np.uint8)).astype(np.float32) / 255.0
    outer_glow = cv2.GaussianBlur(outer_edge, (3, 3), 0) * 1.2

    gx = cv2.Sobel(l_u8, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(l_u8, cv2.CV_32F, 0, 1, ksize=3)
    muscle = np.clip(np.hypot(gx, gy) / 270.0, 0.0, 1.0) * m_roi
    # Right-facing edge catches fiery explosion rim light!
    right_rim = np.clip(-gx / 180.0, 0.0, 1.0) * m_roi + outer_glow * (np.linspace(0.15, 1.0, cx1 - cx0)[None, :])

    l_c = np.clip((l_roi - 0.05) / 0.90, 0.0, 1.0) ** 1.05

    # Natural dramatic warm-chiaroscuro fighter skin/shorts shading
    nat_b = 18.0 + 155.0 * (l_c ** 1.18)
    nat_g = 22.0 + 188.0 * (l_c ** 1.06)
    nat_r = 28.0 + 228.0 * (l_c ** 0.94)

    # Cyber point-cloud cyan hologram shading
    hol_b = 35.0 + 220.0 * l_c + 115.0 * muscle + 235.0 * outer_glow
    hol_g = 28.0 + 225.0 * l_c + 130.0 * muscle + 245.0 * outer_glow
    hol_r = 10.0 + 80.0 * (l_c ** 1.3) + 45.0 * muscle + 85.0 * outer_glow

    body = np.zeros((cy1 - cy0, cx1 - cx0, 3), dtype=np.float32)
    body[:, :, 0] = (1.0 - holo_mix) * nat_b + holo_mix * hol_b + 135.0 * outer_glow * (1.0 - fire_rim * 0.6)
    body[:, :, 1] = (1.0 - holo_mix) * nat_g + holo_mix * hol_g + 155.0 * outer_glow + 145.0 * fire_rim * right_rim
    body[:, :, 2] = (1.0 - holo_mix) * nat_r + holo_mix * hol_r + 55.0 * outer_glow + 245.0 * fire_rim * right_rim

    out = canvas.copy().astype(np.float32)
    alpha_map = np.clip(m_roi * 0.96 + outer_glow * 0.48 * holo_mix, 0.0, 1.0)[:, :, None] * opacity
    roi_dst = out[cy0:cy1, cx0:cx1]
    out[cy0:cy1, cx0:cx1] = roi_dst * (1.0 - alpha_map) + np.clip(body, 0.0, 255.0) * alpha_map
    return np.clip(out, 0, 255).astype(np.uint8)


def draw_tornado_vortex_and_bomb_foot(
    frame: np.ndarray,
    idx: int,
    spin_p: float,
    fx_center: float,
    fy_center: float,
    foot_xy: tuple,
    bomb_charge: float,
) -> np.ndarray:
    """Draw swirling 360-degree tornado wind ribbons + glowing plasma bomb charge on kicking foot!"""
    out = frame.copy()

    # 1. Swirling helical tornado rings around spinning airborne fighter
    vortex_layer = out.copy()
    for r_i, y_off in enumerate((-26, -6, 14, 32)):
        ang_rot = int((idx * 28 + r_i * 55) % 360)
        rx = int(36 + 14 * math.sin(r_i * 1.1 + spin_p * 3.0))
        ry = int(9 + 3 * r_i)
        col = (245, 240, 85) if r_i % 2 == 0 else (120, 215, 255)
        cv2.ellipse(
            vortex_layer,
            (int(fx_center), int(fy_center + y_off)),
            (rx, ry),
            -10,
            ang_rot,
            ang_rot + 155,
            col,
            2 if r_i == 1 else 1,
            cv2.LINE_AA,
        )
    out = cv2.addWeighted(vortex_layer, 0.55 * clamp01(spin_p * 1.5), out, 1.0 - 0.55 * clamp01(spin_p * 1.5), 0)

    # 2. Bomb-foot thermobaric warhead charge & sweeping tornado kick slash arc!
    if bomb_charge > 0.02:
        kx, ky = int(foot_xy[0]), int(foot_xy[1])
        bomb_layer = out.copy()

        # Blazing crescent tornado-kick motion trail leading into the foot!
        arc_span = int(35 + 95 * bomb_charge)
        cv2.ellipse(
            bomb_layer,
            (int(fx_center + 14), int(ky + 12)),
            (max(18, int(kx - fx_center - 8)), 26),
            -16,
            210 - arc_span,
            218,
            (40, 155, 255),
            5,
            cv2.LINE_AA,
        )
        cv2.ellipse(
            bomb_layer,
            (int(fx_center + 14), int(ky + 12)),
            (max(18, int(kx - fx_center - 8)), 26),
            -16,
            215 - int(arc_span * 0.65),
            218,
            (215, 250, 255),
            2,
            cv2.LINE_AA,
        )

        # Glowing plasma bomb orb right on the fighter's kicking foot!
        r_outer = int(8 + 13 * bomb_charge)
        r_mid = int(5 + 8 * bomb_charge)
        r_core = int(3 + 4 * bomb_charge)
        cv2.circle(bomb_layer, (kx, ky), r_outer, (30, 110, 255), -1, cv2.LINE_AA)
        cv2.circle(bomb_layer, (kx, ky), r_mid, (85, 215, 255), -1, cv2.LINE_AA)
        cv2.circle(bomb_layer, (kx, ky), r_core, (240, 255, 255), -1, cv2.LINE_AA)

        # Target lock reticle snapping onto the BIG AI CORP wall right ahead of his bomb-foot
        if bomb_charge > 0.35:
            tx, ty = 154, 82
            ret_r = int(18 - 8 * bomb_charge)
            cv2.circle(bomb_layer, (tx, ty), ret_r, (60, 190, 255), 1, cv2.LINE_AA)
            cv2.line(bomb_layer, (tx - ret_r - 4, ty), (tx + ret_r + 4, ty), (60, 190, 255), 1, cv2.LINE_AA)
            cv2.line(bomb_layer, (tx, ty - ret_r - 4), (tx, ty + ret_r + 4), (60, 190, 255), 1, cv2.LINE_AA)

        out = cv2.addWeighted(bomb_layer, 0.84 * bomb_charge, out, 1.0 - 0.84 * bomb_charge, 0)

    return out


def _build_chest_emblem_rgba(w: int = 440, h: int = 200):
    """
    Pre-render the supersampled rebel chest inscription:
        (Anarchy-A)Ireka.one
        we help you break free
    Returns (bgr_float, alpha_float) at (h, w) ready to project onto the fighter's chest!
    """
    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    alpha = np.zeros((h, w), dtype=np.uint8)

    # 1. Draw iconic Anarchy-A ('(A)') on the left of 'Ireka.one'!
    # Circle center at (74, 72), radius 34; piercing rebel 'A' legs & slashing crossbar extending outside ring!
    acx, acy, ar = 74, 72, 33

    def draw_anarchy_a(target, color, thick_scale: float = 1.0, extra_pad: int = 0):
        t_ring = max(2, int(round(5 * thick_scale)) + extra_pad)
        t_bar = max(2, int(round(6 * thick_scale)) + extra_pad)
        # Rebel circle
        cv2.circle(target, (acx, acy), ar, color, t_ring, cv2.LINE_AA)
        # Left & right legs of 'A' (apex pokes 11px above circle, legs flare 9px past bottom of circle!)
        apex = (acx + 1, acy - ar - 11)
        leg_l = (acx - int(ar * 0.82), acy + ar + 9)
        leg_r = (acx + int(ar * 0.84), acy + ar + 9)
        cv2.line(target, apex, leg_l, color, t_bar, cv2.LINE_AA)
        cv2.line(target, apex, leg_r, color, t_bar, cv2.LINE_AA)
        # Slashing slightly-tilted rebel horizontal crossbar extending well outside the circle!
        bar_l = (acx - ar - 13, acy + 8)
        bar_r = (acx + ar + 14, acy + 3)
        cv2.line(target, bar_l, bar_r, color, t_bar, cv2.LINE_AA)

    # First stamp dark charcoal tattoo/stencil shadow border into bgr & alpha so it pops on bright skin
    shadow_m = np.zeros((h, w), dtype=np.uint8)
    draw_anarchy_a(shadow_m, 255, thick_scale=1.0, extra_pad=7)

    core_m = np.zeros((h, w), dtype=np.uint8)
    draw_anarchy_a(core_m, 255, thick_scale=1.0, extra_pad=0)

    # Color the Anarchy-A: fiery rebel crimson-orange halo + incandescent white-amber core
    halo_m = cv2.GaussianBlur(shadow_m, (9, 9), 0)
    alpha = np.maximum(alpha, halo_m)
    alpha = np.maximum(alpha, shadow_m)

    # Dark outline base
    bgr[shadow_m > 20] = (14, 12, 18)
    # Fiery crimson-amber stroke
    rim_only = (shadow_m > 40) & (core_m == 0)
    bgr[rim_only] = (20, 45, 195)
    # Bright rebel flame-white/amber core on Anarchy-A
    bgr[core_m > 40] = (185, 240, 255)
    draw_anarchy_a(bgr, (95, 195, 255), thick_scale=0.85, extra_pad=0)
    draw_anarchy_a(bgr, (235, 252, 255), thick_scale=0.45, extra_pad=0)

    # 2. Render crisp serif capital 'I' + "reka.one" next to Anarchy-A, and "we help you break free" underneath!
    if HAS_PIL:
        rgba = np.dstack([cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), alpha])
        pil_im = Image.fromarray(rgba, mode="RGBA")
        draw = ImageDraw.Draw(pil_im)

        f_main = _load_font(52, bold=True)
        f_sub = _load_font(30, bold=True)

        # Draw unmistakable SERIF capital 'I' at x=128 (top bar, vertical stem, bottom bar) + "reka.one" at x=145!
        ix_c, iy_top, iy_bot = 131, 49, 91
        # Dark outline for serif 'I'
        draw.rectangle([ix_c - 12, iy_top - 4, ix_c + 12, iy_top + 8], fill=(12, 10, 14, 248))
        draw.rectangle([ix_c - 12, iy_bot - 8, ix_c + 12, iy_bot + 4], fill=(12, 10, 14, 248))
        draw.rectangle([ix_c - 7, iy_top, ix_c + 7, iy_bot], fill=(12, 10, 14, 248))
        # Cyan glow rim for serif 'I'
        draw.rectangle([ix_c - 10, iy_top - 2, ix_c + 10, iy_top + 6], fill=(25, 185, 225, 255))
        draw.rectangle([ix_c - 10, iy_bot - 6, ix_c + 10, iy_bot + 2], fill=(25, 185, 225, 255))
        draw.rectangle([ix_c - 5, iy_top, ix_c + 5, iy_bot], fill=(25, 185, 225, 255))

        tx_main, ty_main = 144, 41
        for ox, oy in ((-4, 0), (4, 0), (0, -4), (0, 4), (-3, -3), (3, 3), (-3, 3), (3, -3)):
            draw.text((tx_main + ox, ty_main + oy), "reka.one", font=f_main, fill=(12, 10, 14, 248))
        for ox, oy in ((-2, 0), (2, 0), (0, -2), (0, 2)):
            draw.text((tx_main + ox, ty_main + oy), "reka.one", font=f_main, fill=(25, 185, 225, 255))
        # Pure white core for serif 'I' + "reka.one"
        draw.rectangle([ix_c - 8, iy_top, ix_c + 8, iy_top + 4], fill=(248, 254, 255, 255))
        draw.rectangle([ix_c - 8, iy_bot - 4, ix_c + 8, iy_bot], fill=(248, 254, 255, 255))
        draw.rectangle([ix_c - 3, iy_top, ix_c + 3, iy_bot], fill=(248, 254, 255, 255))
        draw.text((tx_main, ty_main), "reka.one", font=f_main, fill=(248, 254, 255, 255))

        # Subtitle: "we help you break free" positioned cleanly right below '(A)Ireka.one' (y = 118)
        sub_txt = "we help you break free"
        bb_s = draw.textbbox((0, 0), sub_txt, font=f_sub)
        sw_txt = bb_s[2] - bb_s[0]
        tx_sub = (w - sw_txt) // 2 - bb_s[0]
        ty_sub = 120
        for ox, oy in ((-4, 0), (4, 0), (0, -4), (0, 4), (-3, -3), (3, 3), (-3, 3), (3, -3)):
            draw.text((tx_sub + ox, ty_sub + oy), sub_txt, font=f_sub, fill=(8, 8, 12, 252))
        draw.text((tx_sub, ty_sub), sub_txt, font=f_sub, fill=(255, 235, 135, 255))

        arr = np.array(pil_im)
        bgr = cv2.cvtColor(arr[:, :, :3], cv2.COLOR_RGB2BGR)
        alpha = arr[:, :, 3]
    else:
        cv2.putText(bgr, "Ireka.one", (122, 92), cv2.FONT_HERSHEY_DUPLEX, 1.65, (12, 12, 16), 7, cv2.LINE_AA)
        cv2.putText(bgr, "Ireka.one", (122, 92), cv2.FONT_HERSHEY_DUPLEX, 1.65, (245, 252, 255), 3, cv2.LINE_AA)
        cv2.putText(alpha, "Ireka.one", (122, 92), cv2.FONT_HERSHEY_DUPLEX, 1.65, 255, 7, cv2.LINE_AA)
        cv2.putText(bgr, "we help you break free", (36, 158), cv2.FONT_HERSHEY_SIMPLEX, 0.88, (12, 12, 16), 5, cv2.LINE_AA)
        cv2.putText(bgr, "we help you break free", (36, 158), cv2.FONT_HERSHEY_SIMPLEX, 0.88, (145, 232, 255), 2, cv2.LINE_AA)
        cv2.putText(alpha, "we help you break free", (36, 158), cv2.FONT_HERSHEY_SIMPLEX, 0.88, 255, 5, cv2.LINE_AA)

    return bgr.astype(np.float32), (alpha.astype(np.float32) / 255.0)


CHEST_EMBLEM_BGR, CHEST_EMBLEM_ALPHA = _build_chest_emblem_rgba()


def render_hero_chest_zoom(
    backdrop: np.ndarray,
    bank: FighterSignatureBank,
    zoom_p: float,
    hold_p: float,
    idx: int,
) -> np.ndarray:
    """
    Render Act IV: Smooth camera dolly-zoom right onto the Fighter's bare chest (#22 1080p cutout)
    with '(A)Ireka.one / we help you break free' locked physically onto his pectorals!
    """
    H = W = 240
    frame = backdrop.copy().astype(np.float32)

    # Drifting victory embers & liberated cyan point-cloud sparks behind the fighter's shoulders
    rng = np.random.default_rng(303)
    for k in range(38):
        bx = (rng.uniform(0, 240) - idx * rng.uniform(0.3, 1.1)) % 240
        by = (rng.uniform(0, 240) - idx * rng.uniform(0.8, 2.1)) % 240
        col = (240, 235, 65) if k % 2 == 0 else (45, 165, 255)
        cv2.circle(frame, (int(bx), int(by)), 1 if k % 3 else 2, col, -1, cv2.LINE_AA)

    hero_bgr = bank.hero_bgr    # (440, 360, 3) native 1080p upper-body cutout!
    hero_mask = bank.hero_mask  # (440, 360)

    # Smooth exponential dolly-zoom from medium hero shot (zoom_p=0) -> upper-chest close-up (zoom_p=1)
    z_curve = ease_in_out(zoom_p) + 0.04 * hold_p  # gentle continued micro-push during final hold!
    # In hero_bgr (360 x 440), the broad open upper-mid pectorals sit at (180, 184), well above hands (y~285)!
    chest_u, chest_v = 180.0, 184.0
    scale = 0.44 + 0.47 * z_curve  # tw grows from 158px -> 334px (framing jawline, collarbones & broad pecs!)

    # Target screen coordinates for chest center: dead-center (120, 114) so hands stay cleanly below text
    scr_cx = 120.0
    scr_cy = 122.0 - 8.0 * ease_in_out(zoom_p)

    tw = int(round(360 * scale))
    th = int(round(440 * scale))
    x0 = int(round(scr_cx - chest_u * scale))
    y0 = int(round(scr_cy - chest_v * scale))

    # 1. Stamp the '(A)Ireka.one / we help you break free' inscription DIRECTLY onto a copy of hero_bgr
    # in chest-space BEFORE scaling, so it moves/scales with subpixel precision locked to his chest skin!
    hero_canvas = hero_bgr.astype(np.float32).copy()
    ew_dst, eh_dst = 248, 112
    ex0 = int(round(chest_u - ew_dst * 0.5))
    ey0 = int(round(chest_v - eh_dst * 0.48))

    emb_bgr = cv2.resize(CHEST_EMBLEM_BGR, (ew_dst, eh_dst), interpolation=cv2.INTER_AREA)
    emb_alp = cv2.resize(CHEST_EMBLEM_ALPHA, (ew_dst, eh_dst), interpolation=cv2.INTER_AREA)

    # Modulate slightly by underlying pectoral skin luminance so muscle contour & lighting show naturally,
    # while keeping text core razor-sharp and ultra-high contrast!
    skin_patch = hero_canvas[ey0:ey0 + eh_dst, ex0:ex0 + ew_dst]
    skin_luma = (0.114 * skin_patch[:, :, 0] + 0.587 * skin_patch[:, :, 1] + 0.299 * skin_patch[:, :, 2]) / 255.0
    contour_shade = np.clip(0.80 + 0.32 * skin_luma, 0.78, 1.12)[:, :, None]

    # Traveling bright rebel glint across '(A)Ireka.one' during hero chest hold!
    if hold_p > 0.05:
        gx_grid = np.linspace(0.0, 1.0, ew_dst, dtype=np.float32)[None, :]
        glint_pos = -0.2 + hold_p * 1.45
        glint = np.exp(-((gx_grid - glint_pos) ** 2) / 0.012)[:, :, None] * 85.0
    else:
        glint = 0.0

    emb_lit = np.clip(emb_bgr * contour_shade + glint, 0.0, 255.0)
    # Keep emblem strictly inside fighter body mask
    body_clip = np.clip(hero_mask[ey0:ey0 + eh_dst, ex0:ex0 + ew_dst].astype(np.float32) / 200.0, 0.0, 1.0)
    a3 = (emb_alp * body_clip * clamp01(0.55 + 0.65 * zoom_p))[:, :, None]
    hero_canvas[ey0:ey0 + eh_dst, ex0:ex0 + ew_dst] = skin_patch * (1.0 - a3) + emb_lit * a3

    # 2. Resize & composite the hero fighter onto the 240x240 frame
    hero_scaled = cv2.resize(np.clip(hero_canvas, 0, 255).astype(np.uint8), (tw, th), interpolation=cv2.INTER_AREA)
    mask_scaled = cv2.resize(hero_mask, (tw, th), interpolation=cv2.INTER_LINEAR).astype(np.float32) / 255.0

    cx0, cy0 = max(0, x0), max(0, y0)
    cx1, cy1 = min(W, x0 + tw), min(H, y0 + th)
    if cx1 > cx0 and cy1 > cy0:
        sx0, sy0 = cx0 - x0, cy0 - y0
        sx1, sy1 = sx0 + (cx1 - cx0), sy0 + (cy1 - cy0)
        h_roi = hero_scaled[sy0:sy1, sx0:sx1].astype(np.float32)
        m_roi = np.clip((mask_scaled[sy0:sy1, sx0:sx1] - 0.12) / 0.75, 0.0, 1.0)

        # Subtle dual cyber-cyan (left) & rebel-ember (right) shoulder rim light
        m_u8 = (m_roi * 255.0).astype(np.uint8)
        rim = cv2.GaussianBlur(
            cv2.morphologyEx(m_u8, cv2.MORPH_GRADIENT, np.ones((2, 2), np.uint8)).astype(np.float32) / 255.0,
            (3, 3),
            0,
        )
        x_ramp = np.linspace(0.0, 1.0, cx1 - cx0, dtype=np.float32)[None, :]
        h_roi[:, :, 0] += rim * (180.0 * (1.0 - x_ramp))
        h_roi[:, :, 1] += rim * 145.0
        h_roi[:, :, 2] += rim * (215.0 * x_ramp)

        dst_roi = frame[cy0:cy1, cx0:cx1]
        frame[cy0:cy1, cx0:cx1] = dst_roi * (1.0 - m_roi[:, :, None]) + np.clip(h_roi, 0, 255) * m_roi[:, :, None]

    out = np.clip(frame, 0, 255).astype(np.uint8)

    # Sleek minimal AIcam OS micro-tag at bottom edge during final hold
    if hold_p > 0.15:
        ta = clamp01((hold_p - 0.15) / 0.35)
        bar_layer = out.copy()
        cv2.rectangle(bar_layer, (0, 224), (240, 240), (8, 8, 12), -1)
        out = cv2.addWeighted(bar_layer, 0.62 * ta, out, 1.0 - 0.62 * ta, 0)
        c_tag = (int(225 * ta), int(245 * ta), int(65 * ta))
        cv2.putText(out, "AIcam // ESP32-P4", (52, 235), cv2.FONT_HERSHEY_SIMPLEX, 0.42, c_tag, 1, cv2.LINE_AA)

    return out


class BootMovieDirector:
    """Orchestrates all 4 acts across the 240x240 @ 24fps timeline."""

    def __init__(self, bank: FighterSignatureBank):
        self.bank = bank
        self.pc_rig = PointCloudFighterRig(bank)
        self.building = BigAiCorpBuilding()

    def render_frame(self, idx: int, total: int = 144) -> np.ndarray:
        W = H = 240

        # Proportional act boundaries (default 144 frames = 6.00s @ 24fps)
        f_pc_end = int(round(total * 38 / 144.0))       # 0..37  : Point-cloud builds fighter
        f_impact = int(round(total * 62 / 144.0))       # 38..61 : 360 Tornado kick -> bomb impact at 62!
        f_zoom_start = int(round(total * 88 / 144.0))   # 62..87 : BIG AI CORP explodes & collapses!
        f_hold_start = int(round(total * 114 / 144.0))  # 88..113: Dolly-zoom to fighter's chest; 114..143: Hold!

        # =====================================================================
        # ACT I: Swirling 3D Point-Cloud Builds the Fighter + BIG AI CORP Looms
        # =====================================================================
        if idx < f_pc_end:
            p = idx / float(max(1, f_pc_end - 1))
            frame = draw_cyber_backdrop(idx, horizon_y=198, aftermath=0.0)
            frame = self.building.draw_intact(frame, idx)

            # Fighter pose progresses from bow/stance (#18 -> #45 -> #63) on the left (x_center=64)
            src_f = 18.0 + ease_in_out(max(0.0, (p - 0.35) / 0.65)) * 45.0
            luma, mask, _ = self.bank.sample(src_f)
            fw, fh = 84, 148
            fx0, fy0 = 22, 58

            # Materialization laser scan sweeps down from head (fy0) to feet (fy0+fh) during p in [0.42..0.92]
            if p > 0.40:
                scan_p = clamp01((p - 0.40) / 0.50)
                scan_y = int(round(fy0 + scan_p * (fh + 10)))
                frame = composite_fighter(
                    frame, luma, mask,
                    x0=fx0, y0=fy0, tw=fw, th=fh,
                    holo_mix=1.0 - 0.55 * scan_p,
                    fire_rim=0.0,
                    scan_y=scan_y,
                    opacity=clamp01((p - 0.38) / 0.25),
                )
            else:
                scan_y = -1

            # Render 3D swirling LiDAR point-cloud particles converging onto the fighter!
            pc_conv = clamp01(p / 0.68)
            pc_fade = 1.0 - 0.62 * clamp01((p - 0.62) / 0.38)
            frame = self.pc_rig.render(
                frame, p_global=pc_conv,
                target_x0=fx0, target_y0=fy0, target_w=fw, target_h=fh,
                fade_alpha=pc_fade,
            )

            # Glowing horizontal LiDAR scanline pass during solidification
            if 0.40 < p < 0.92 and 0 <= scan_y < H:
                cv2.line(frame, (12, scan_y), (124, scan_y), (220, 255, 190), 2, cv2.LINE_AA)
                cv2.putText(frame, "3D POINTCLOUD LOCK", (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (210, 245, 70), 1, cv2.LINE_AA)

        # =====================================================================
        # ACT II: 360-Degree Airborne Tornado Kick & Bomb-Foot Ignition!
        # =====================================================================
        elif idx < f_impact:
            u = (idx - f_pc_end) / float(max(1, f_impact - f_pc_end))
            frame = draw_cyber_backdrop(idx, horizon_y=198, aftermath=0.0)
            frame = self.building.draw_intact(frame, idx)

            # Sample real 360.mp4 tornado kick frames #64.0 -> #115.0!
            src_f = 64.0 + u * 51.0
            luma, mask, bbox = self.bank.sample(src_f)

            # Preserve true aspect ratio of each dynamic spinning/kicking pose & real airborne jump elevation!
            bw_1080 = max(200.0, float(bbox[2] - bbox[0]))
            bh_1080 = max(300.0, float(bbox[3] - bbox[1]))
            # Scale relative to standing height ~1520px -> 148px on 240x240 screen
            px_scale = 148.0 / 1500.0
            fw = int(round(bw_1080 * px_scale * (1.0 + 0.14 * u)))
            fh = int(round(bh_1080 * px_scale * (1.0 + 0.14 * u)))

            # Fighter leaps upward & lunges right so at u->1.0 (#115) his kicking foot reaches (154, 82) on BIG AI CORP!
            jump_lift = math.sin(clamp01((u - 0.18) / 0.82) * math.pi * 0.68) * 38.0
            fx_center = 64.0 + 44.0 * ease_in_out(u)
            fy_bottom = 206.0 - jump_lift
            fx0 = int(round(fx_center - fw * 0.5))
            fy0 = int(round(fy_bottom - fh))

            bomb_charge = clamp01((u - 0.58) / 0.42)
            frame = composite_fighter(
                frame, luma, mask,
                x0=fx0, y0=fy0, tw=fw, th=fh,
                holo_mix=0.42 * (1.0 - 0.6 * u),
                fire_rim=0.75 * bomb_charge,
                opacity=1.0,
            )

            # Kicking foot position on right upper corner of fighter bbox during kick extension (#109..#115)
            foot_x = fx0 + fw * (0.72 + 0.25 * bomb_charge)
            foot_y = fy0 + fh * (0.48 - 0.28 * bomb_charge)
            frame = draw_tornado_vortex_and_bomb_foot(
                frame, idx,
                spin_p=u,
                fx_center=fx_center,
                fy_center=fy0 + fh * 0.48,
                foot_xy=(foot_x, foot_y),
                bomb_charge=bomb_charge,
            )

        # =====================================================================
        # ACT III: BOMB-FOOT DETONATION — "BIG AI CORP" Shatters & Explodes!
        # =====================================================================
        elif idx < f_zoom_start:
            dt = float(idx - f_impact)
            aftermath = clamp01(dt / 18.0)
            frame = draw_cyber_backdrop(idx, horizon_y=198, aftermath=aftermath)

            # Fighter holds airborne tornado kick follow-through (dt=0..10), then drops into hero landing!
            if dt < 16:
                src_f = min(116.0, 115.0 + dt * 0.1)
                luma, mask, bbox = self.bank.sample(src_f)
                px_scale = (148.0 / 1500.0) * 1.14
                fw = int(round(float(bbox[2] - bbox[0]) * px_scale))
                fh = int(round(float(bbox[3] - bbox[1]) * px_scale))
                # Lands smoothly downward and slightly toward center
                drop = ease_in_cubic(max(0.0, (dt - 4.0) / 12.0)) * 34.0
                fx0 = int(round(108.0 - dt * 0.6 - fw * 0.5))
                fy0 = int(round(168.0 + drop - fh))
                f_op = clamp01(1.0 - (dt - 10.0) / 6.0)
                frame = composite_fighter(
                    frame, luma, mask,
                    x0=fx0, y0=fy0, tw=fw, th=fh,
                    holo_mix=0.15,
                    fire_rim=clamp01(1.0 - dt / 14.0),
                    opacity=f_op,
                )

            # Cross-fade hero standing fighter (#22) emerging through the smoke from dt=11..25!
            if dt >= 10:
                hero_in = clamp01((dt - 10.0) / 11.0)
                hero_frame = render_hero_chest_zoom(frame, self.bank, zoom_p=0.0, hold_p=0.0, idx=idx)
                frame = cv2.addWeighted(hero_frame, hero_in, frame, 1.0 - hero_in, 0)

            # Render exploding BIG AI CORP Voronoi chunks, fireballs & shockwaves OVER scene!
            frame = self.building.draw_exploding(frame, dt)

            # Damped high-energy camera shake from the bomb-foot detonation (first 9 frames)!
            if 1 <= dt <= 9:
                amp = (10.0 - dt) * 0.85
                sx = int(round(amp * math.sin(dt * 2.7)))
                sy = int(round(amp * math.cos(dt * 3.4)))
                M_sh = np.float32([[1, 0, sx], [0, 1, sy]])
                frame = cv2.warpAffine(frame, M_sh, (W, H), borderMode=cv2.BORDER_REPLICATE)

        # =====================================================================
        # ACT IV: Dolly-Zoom to Fighter's Chest: (A)Ireka.one - we help you break free
        # =====================================================================
        else:
            zoom_p = clamp01((idx - f_zoom_start) / float(max(1, f_hold_start - f_zoom_start)))
            hold_p = clamp01((idx - f_hold_start) / float(max(1, (total - 1) - f_hold_start)))

            bg = draw_cyber_backdrop(idx, horizon_y=235, aftermath=1.0)
            frame = render_hero_chest_zoom(bg, self.bank, zoom_p=zoom_p, hold_p=hold_p, idx=idx)

            # Trailing late rubble embers during first 6 frames of zoom
            dt = float(idx - f_impact)
            if dt < 32:
                frame = self.building.draw_exploding(frame, dt)

        # Smooth fade-in (first 5 frames) and clean fade-out (final 6 frames)
        fade = 1.0
        if idx < 5:
            fade = (idx + 1) / 5.0
        elif idx > total - 7:
            fade = max(0.0, (total - 1 - idx) / 6.0)
        if fade < 0.999:
            frame = (frame.astype(np.float32) * fade).astype(np.uint8)

        return frame


def generate_builtin(
    out_path: str,
    frames: int = 144,
    quality: int = 77,
    preview_mp4: str = "",
) -> None:
    bank = FighterSignatureBank(SIGNATURE_NPZ)
    director = BootMovieDirector(bank)
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)

    writer = None
    if preview_mp4:
        os.makedirs(os.path.dirname(os.path.abspath(preview_mp4)), exist_ok=True)
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(preview_mp4, fourcc, 24.0, (240, 240))

    total_bytes = 0
    max_frame_bytes = 0
    with open(out_path, "wb") as f:
        for i in range(frames):
            bgr = director.render_frame(i, frames)
            jpg = encode_baseline_jpeg(bgr, quality=quality)
            f.write(jpg)
            if writer is not None:
                writer.write(bgr)
            total_bytes += len(jpg)
            if len(jpg) > max_frame_bytes:
                max_frame_bytes = len(jpg)

    if writer is not None:
        writer.release()

    print(
        f"Generated {out_path}: {frames} frames (240x240 @ 24fps = {frames / 24.0:.2f}s), "
        f"{total_bytes / 1024:.1f} KB (avg {total_bytes / frames / 1024:.1f} KB/frame, max {max_frame_bytes / 1024:.1f} KB)"
    )
    if preview_mp4:
        print(f"Exported MP4 preview: {preview_mp4} ({os.path.getsize(preview_mp4) / 1024:.1f} KB)")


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
    ap.add_argument("--preview", "-p", default="", help="Optional MP4 preview output path")
    ap.add_argument("--frames", type=int, default=144, help="Frame count for generated animation (default 144 @ 24fps)")
    ap.add_argument("--fps", type=int, default=24, help="Target FPS when converting input video")
    ap.add_argument("--max-sec", type=float, default=5.5, help="Max duration in seconds when converting input video")
    ap.add_argument("--quality", type=int, default=77, help="JPEG quality 1..95 (default 77)")
    args = ap.parse_args()

    if args.input:
        convert_video(args.input, args.output, fps=args.fps, max_sec=args.max_sec, quality=args.quality)
    else:
        generate_builtin(args.output, frames=args.frames, quality=args.quality, preview_mp4=args.preview)


if __name__ == "__main__":
    main()
