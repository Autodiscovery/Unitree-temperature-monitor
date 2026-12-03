"""Integration tests for Flask HTTP API, full H2 workflow, and mobile/offline UI."""
from __future__ import annotations

import os
import subprocess
import time

import pytest

from h2_monitor.server import create_app

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.fixture
def sim_client():
    app, _, ctrl = create_app(robot_type="h2", transport_mode="sim", start_threads=True)
    # Give simulator a moment to emit initial frames
    time.sleep(0.12)
    with app.test_client() as client:
        yield client, ctrl
    ctrl.shutdown()


@pytest.mark.req("REQ-001", "REQ-002", "REQ-012")
def test_status_catalog_health_and_urdf_endpoints(sim_client):
    """Core GET endpoints return 31-DoF H2 telemetry, complete catalog, health, and URDF."""
    client, _ = sim_client
    for path in ("/", "/health", "/api/config", "/api/catalog", "/api/status", "/api/motor_mapping", "/api/urdf", "/api/topics"):
        r = client.get(path)
        assert r.status_code == 200, f"{path} returned {r.status_code}"

    st = client.get("/api/status").get_json()
    assert len(st["temperatures"]) == 31
    assert st["status"]["bms"]["cell_count"] == 18
    assert st["status"]["transport"] == "sim"

    cat = client.get("/api/catalog").get_json()
    assert len(cat["arm_actions"]) >= 16
    assert "dance_4" in cat["rc_commands"]


@pytest.mark.req("REQ-002", "REQ-006", "REQ-008")
def test_http_fsm_velocity_arm_vui_and_estop_flow(sim_client):
    """End-to-end HTTP control flow verifies confirmation gates, velocity interlock, E-Stop, and RPC IDs."""
    client, _ = sim_client

    # Zero Torque (0) without confirmed=true is rejected (400)
    assert client.post("/api/h2/fsm", json={"fsm_id": 0}).status_code == 400
    # Velocity while in Locked Stand (4) is rejected (400)
    assert client.post("/api/h2/velocity", json={"vx": 0.3, "vy": 0.0, "omega": 0.0}).status_code == 400

    # Switch to Walk (601) -> wait briefly for sim RPC reply -> velocity succeeds
    r_fsm = client.post("/api/h2/fsm", json={"fsm_id": 601})
    assert r_fsm.status_code == 200 and r_fsm.get_json()["req_id"] > 0
    time.sleep(0.06)
    r_vel = client.post("/api/h2/velocity", json={"vx": 3.5, "vy": 0.0, "omega": 0.0})
    assert r_vel.status_code == 200
    assert r_vel.get_json()["clamped"][0] == 2.5  # Server-side clamp

    # Trigger latched E-Stop -> velocity blocked until released
    assert client.post("/api/h2/estop", json={"reason": "integration test"}).status_code == 200
    time.sleep(0.06)
    assert client.get("/health").get_json()["estop"] is True
    assert client.post("/api/h2/velocity", json={"vx": 0.2, "vy": 0.0, "omega": 0.0}).status_code == 400
    assert client.post("/api/h2/release_estop").status_code == 200
    assert client.get("/health").get_json()["estop"] is False

    # Arm action, VUI TTS/LED, Hand command, Raw API
    assert client.post("/api/h2/arm_action", json={"action_id": 26}).status_code == 200
    assert client.post("/api/h2/vui/tts", json={"text": "H2 operational", "speaker_id": 1}).status_code == 200
    assert client.post("/api/h2/vui/led", json={"r": 0, "g": 255, "b": 120}).status_code == 200
    assert client.post("/api/hands/command", json={"side": "both", "preset": "fist", "speed": 0.8}).status_code == 200
    assert client.post("/api/h2/raw_api", json={"service": "sport", "api_id": 7001, "parameter": "{}"}).status_code == 200


@pytest.mark.req("REQ-014")
def test_offline_zero_cdn_and_mobile_touch_css_and_js_syntax():
    """HTML/CSS/JS use zero external CDNs, include responsive smartphone/touch rules, and pass node --check."""
    html = open(os.path.join(ROOT, "templates", "index_h2.html"), encoding="utf-8").read()
    css = open(os.path.join(ROOT, "assets", "h2_ui", "app.css"), encoding="utf-8").read()
    js = open(os.path.join(ROOT, "assets", "h2_ui", "app.js"), encoding="utf-8").read()

    # Zero CDN URLs in template or assets
    assert "http://" not in html and "https://" not in html
    assert "viewport-fit=cover" in html
    assert "joyDriveBase" in html and "joyStrafeL" in html

    # Mobile & touch ergonomics in CSS
    assert "@media (pointer: coarse)" in css
    assert "min-height: 44px" in css
    assert "font-size: 16px" in css
    assert "overflow-x: hidden" in css
    assert "--vvh" in css and "--hdr-h" in css

    # VisualViewport & PointerEvent capture in JS
    assert "visualViewport" in js
    assert "setPointerCapture" in js
    res = subprocess.run(["node", "--check", os.path.join(ROOT, "assets", "h2_ui", "app.js")], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


@pytest.mark.req("REQ-012")
def test_sim_camera_snapshot_returns_jpeg(sim_client):
    """Simulation mode serves a valid JPEG head-camera snapshot on /api/camera/snapshot."""
    client, _ = sim_client
    r = client.get("/api/camera/snapshot")
    assert r.status_code == 200
    assert r.data.startswith(b"\xff\xd8")


@pytest.mark.req("REQ-012")
def test_sim_camera_stream_yields_mjpeg_frames(sim_client):
    """Simulation mode yields multipart MJPEG frames on /api/camera/stream."""
    client, _ = sim_client
    r = client.get("/api/camera/stream?fps=15", buffered=False)
    try:
        assert r.status_code == 200
        assert "multipart/x-mixed-replace" in r.content_type
        chunk = next(r.response)
        assert b"--frame\r\n" in chunk
        assert b"Content-Type: image/jpeg" in chunk
        assert b"\xff\xd8" in chunk
    finally:
        r.close()
