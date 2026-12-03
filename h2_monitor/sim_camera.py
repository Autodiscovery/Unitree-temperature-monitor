"""Synthetic Unitree H2 head-camera renderer for simulation & headless fallback.

Generates a perspective studio scene (tilted horizon from pelvis IMU, scrolling
floor grid & colored landmark pillars from odom + head_yaw) encoded as JPEG/RGB8
so `/camera/image_raw` and `/api/camera/stream` work identically in simulation.
"""
from __future__ import annotations

import io
import math
import time
from typing import Any

from PIL import Image, ImageDraw


def render_sim_camera_frame(state: dict[str, Any] | None = None, width: int = 640, height: int = 480) -> tuple[bytes, bytes]:
    """Return `(jpeg_bytes, rgb_bytes)` for the simulated H2 binocular head camera."""
    st = state or {}
    odom = st.get("odom") or {}
    imu = st.get("imu_pelvis") or {}
    mm = st.get("motion_mode") or {}
    positions = st.get("positions") or []

    rpy = imu.get("rpy") or [0.0, 0.0, 0.0]
    roll = float(rpy[0]) if len(rpy) > 0 else 0.0
    pitch = float(rpy[1]) if len(rpy) > 1 else 0.0

    ox = float(odom.get("x", 0.0))
    oy = float(odom.get("y", 0.0))
    yaw = float(odom.get("yaw", 0.0))
    vx = float(odom.get("vx", 0.0))

    head_yaw = 0.0
    head_pitch = 0.0
    for p in positions:
        mid = p.get("motor_id")
        if mid == 29:
            head_pitch = float(p.get("position", 0.0))
        elif mid == 30:
            head_yaw = float(p.get("position", 0.0))

    cam_yaw = yaw + head_yaw
    cam_pitch = pitch + head_pitch

    img = Image.new("RGB", (width, height), (150, 166, 186))
    draw = ImageDraw.Draw(img)

    # Horizon & ground polygon tilted by pelvis roll + head pitch
    horizon_y = height * 0.44 + cam_pitch * 210.0
    tilt_dy = math.tan(max(-0.45, min(0.45, roll))) * (width * 0.5)
    y_left = horizon_y - tilt_dy
    y_right = horizon_y + tilt_dy
    draw.polygon(
        [(0, y_left), (width, y_right), (width, height), (0, height)],
        fill=(88, 102, 122),
    )
    draw.line([(0, y_left), (width, y_right)], fill=(56, 189, 248), width=2)

    # Project 3D studio world points relative to H2 head pose
    cam_h = float(odom.get("z", 1.04)) + 0.56
    fx = width * 0.78
    fy = width * 0.78
    cx = width * 0.5
    cy = horizon_y
    cy_cos, sy_sin = math.cos(cam_yaw), math.sin(cam_yaw)

    def _proj(wx: float, wy: float, wz: float) -> tuple[float, float, float] | None:
        dx = wx - ox
        dy = wy - oy
        # World -> camera frame (+X forward, +Y left, +Z up)
        fwd = dx * cy_cos + dy * sy_sin
        left = -dx * sy_sin + dy * cy_cos
        if fwd <= 0.25:
            return None
        u = cx - (left / fwd) * fx
        v = cy - ((wz - cam_h) / fwd) * fy
        return u, v, fwd

    # Ground perspective grid centered around robot's current cell
    gx0 = int(math.floor(ox)) - 6
    gy0 = int(math.floor(oy)) - 6
    for gx in range(gx0, gx0 + 13):
        pts = []
        for gy in range(gy0, gy0 + 13):
            p = _proj(float(gx), float(gy), 0.0)
            if p is not None:
                pts.append((p[0], p[1]))
        if len(pts) >= 2:
            draw.line(pts, fill=(116, 132, 152), width=1)
    for gy in range(gy0, gy0 + 13):
        pts = []
        for gx in range(gx0, gx0 + 13):
            p = _proj(float(gx), float(gy), 0.0)
            if p is not None:
                pts.append((p[0], p[1]))
        if len(pts) >= 2:
            draw.line(pts, fill=(116, 132, 152), width=1)

    # Landmark pillars matching Gazebo studio_world
    pillars = [
        (3.5, 1.2, (14, 165, 233)),
        (3.5, -1.2, (245, 158, 11)),
        (-3.5, 1.5, (16, 185, 129)),
    ]
    for px, py, col in pillars:
        bot = _proj(px, py, 0.0)
        top = _proj(px, py, 1.5)
        if bot is not None and top is not None:
            half_w = max(4.0, (0.18 / bot[2]) * fx)
            draw.rectangle(
                [top[0] - half_w, top[1], bot[0] + half_w, bot[1]],
                fill=col,
                outline=(15, 23, 42),
                width=2,
            )

    # Reticle & telemetry HUD
    draw.line([(cx - 10, height / 2), (cx + 10, height / 2)], fill=(224, 242, 254), width=1)
    draw.line([(cx, height / 2 - 10), (cx, height / 2 + 10)], fill=(224, 242, 254), width=1)

    draw.rectangle([10, 10, width - 10, 42], fill=(15, 23, 42))
    fsm_id = mm.get("fsm_id", "--")
    mode_name = mm.get("name", "sim")
    hud = f"UNITREE H2 HEAD CAM  |  /camera/image_raw  |  FSM {fsm_id} ({mode_name})  |  vx={vx:.2f} m/s  pose=({ox:.2f}, {oy:.2f})"
    draw.text((20, 20), hud, fill=(125, 211, 252))

    draw.rectangle([10, height - 34, 290, height - 10], fill=(15, 23, 42))
    draw.text((18, height - 27), f"SIM LIVE  {time.strftime('%H:%M:%S')}  640x480", fill=(134, 239, 172))

    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=80)
    return buf.getvalue(), img.tobytes()


def render_sim_camera_jpeg(state: dict[str, Any] | None = None, width: int = 640, height: int = 480) -> bytes:
    """Return JPEG bytes for the simulated H2 head camera."""
    jpeg_bytes, _ = render_sim_camera_frame(state, width=width, height=height)
    return jpeg_bytes
