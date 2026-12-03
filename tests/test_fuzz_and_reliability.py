"""Interface fuzzing and reliability guard tests (CLAUDE.md §5)."""
from __future__ import annotations

import pytest

from h2_monitor.server import create_app


@pytest.fixture
def fuzz_client():
    app, _, ctrl = create_app(robot_type="h2", transport_mode="sim", start_threads=False)
    with app.test_client() as client:
        yield client, ctrl
    ctrl.shutdown()


@pytest.mark.req("REQ-015")
def test_fuzz_malformed_nan_and_oversized_inputs_rejected_safely(fuzz_client):
    """Malformed JSON, NaN/Inf, wrong types, huge strings, and unknown IDs return 400 without crashing."""
    client, _ = fuzz_client

    # Raw malformed JSON
    for ep in ("/api/h2/fsm", "/api/h2/velocity", "/api/h2/arm_action", "/api/h2/vui/tts", "/api/h2/raw_api"):
        r = client.post(ep, data="{not valid json", content_type="application/json")
        assert r.status_code == 400
        r_list = client.post(ep, json=[1, 2, 3])
        assert r_list.status_code == 400

    # NaN / Inf / booleans / out-of-range
    assert client.post("/api/h2/velocity", json={"vx": float("nan"), "vy": 0, "omega": 0}).status_code == 400
    assert client.post("/api/h2/velocity", json={"vx": "fast", "vy": 0, "omega": 0}).status_code == 400
    assert client.post("/api/h2/fsm", json={"fsm_id": True}).status_code == 400
    assert client.post("/api/h2/fsm", json={"fsm_id": -5}).status_code == 400
    assert client.post("/api/h2/vui/volume", json={"volume": 150}).status_code == 400
    assert client.post("/api/h2/vui/led", json={"r": 300, "g": 0, "b": 0}).status_code == 400
    assert client.post("/api/h2/vui/tts", json={"text": "x" * 500, "speaker_id": 1}).status_code == 400
    assert client.post("/api/h2/raw_api", json={"service": "invalid_svc", "api_id": 1}).status_code == 400
    assert client.post("/api/h2/raw_api", json={"service": "sport", "api_id": 7001, "parameter": "{bad"}).status_code == 400
    assert client.post("/api/hands/command", json={"side": "left", "positions": [0.5, 0.5]}).status_code == 400

    # Server remains healthy after fuzzing
    assert client.get("/health").status_code == 200
