"""Tests for the closed-loop Unitree H2 simulator and fault injection."""
from __future__ import annotations

import json
import pytest

from h2_monitor.simulator import H2Simulator


@pytest.mark.req("REQ-013", "REQ-003")
def test_simulator_sport_fsm_velocity_and_error_codes():
    """H2Simulator handles 7001-7109, rejects velocity when locked, and returns 7302 for invalid FSM."""
    sim = H2Simulator()
    assert sim.fsm_id == 4

    # Invalid FSM -> 7302
    code, _ = sim.handle_api_request("sport", 7101, '{"data": 9999}')
    assert code == 7302

    # Velocity rejected in Locked Stand (4)
    code, _ = sim.handle_api_request("sport", 7105, '{"velocity": [0.3, 0.0, 0.0], "duration": 1.0}')
    assert code == 7301

    # Switch to Walk (601) -> velocity moves odometry
    code, _ = sim.handle_api_request("sport", 7101, '{"data": 601}')
    assert code == 0
    code, _ = sim.handle_api_request("sport", 7105, '{"velocity": [0.4, 0.0, 0.0], "duration": 1.0}')
    assert code == 0
    for _ in range(10):
        snap = sim.step(now=sim._last_step + 0.05)
    assert len(snap["temperatures"]) == 31
    assert snap["odom"]["x"] > 0.02
    assert snap["bms"]["cell_count"] == 18

    # Dynamic FSM list 7008 & Punch 7108
    code, body = sim.handle_api_request("sport", 7008, "{}")
    assert code == 0 and 601 in json.loads(body)["ids"]
    code, _ = sim.handle_api_request("sport", 7108, '{"data": [0.1, 0.2, 0.3]}')
    assert code == 0


@pytest.mark.req("REQ-013", "REQ-004", "REQ-005")
def test_simulator_arm_voice_motion_switcher_and_fault_injection():
    """H2Simulator handles Arm 7106/7107, Voice 1001-1010, MotionSwitcher, RobotState 5202, and faults."""
    sim = H2Simulator()
    assert sim.handle_api_request("arm", 7106, '{"data": 26}')[0] == 0
    assert sim.handle_api_request("arm", 7106, '{"data": 999}')[0] == 7303
    assert sim.handle_api_request("voice", 1001, '{"text": "Test H2", "speaker_id": 1}')[0] == 0
    assert sim.handle_api_request("voice", 1010, '{"R": 255, "G": 0, "B": 128}')[0] == 0
    assert sim.led_rgb == [255, 0, 128]

    # Protected basic_service returns 5202
    assert sim.handle_api_request("robot_state", 1001, '{"name": "basic_service", "switch": 0}')[0] == 5202
    assert sim.handle_api_request("motion_switcher", 1003, "{}")[0] == 0
    assert sim.fsm_id == 1

    # Fault injection
    assert sim.inject_fault("overheat", motor_id=3, temp=82.0)["ok"] is True
    assert sim.inject_fault("motor_fault", motor_id=9, mask=0x10)["ok"] is True
    snap = sim.step(now=sim._last_step + 0.02)
    assert snap["temperatures"][3]["winding"] >= 80
    assert snap["temperatures"][9]["motorstate"] == 0x10
    assert sim.inject_fault("clear")["ok"] is True

    # Walk mode stationary keeps arms straight down and velocity=0; run mode allows 2.0 m/s
    sim2 = H2Simulator()
    sim2.handle_api_request("sport", 7101, '{"data": 601}')
    sim2.handle_api_request("sport", 7105, '{"velocity": [0.0, 0.0, 0.0], "duration": 0.5}')
    snap_idle = sim2.step(now=sim2._last_step + 0.04)
    assert abs(snap_idle["positions"][15]["position"]) < 0.02
    assert abs(snap_idle["positions"][22]["position"]) < 0.02

    code, _ = sim2.handle_api_request("sport", 7105, '{"velocity": [2.0, 0.0, 0.0], "duration": 2.0}')
    assert code == 0
    for _ in range(5):
        snap_run = sim2.step(now=sim2._last_step + 0.04)
    assert snap_run["odom"]["vx"] > 0.5
