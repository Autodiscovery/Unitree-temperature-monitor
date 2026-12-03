"""Unit tests for humanoid safety interlocks, request ID tracking, and alerts."""
from __future__ import annotations

import pytest

from h2_monitor.safety import (
    BatteryMonitor,
    RequestTracker,
    SafetyConfig,
    SafetyInterlock,
    ThermalMonitor,
    shape_joystick,
)


@pytest.mark.req("REQ-002")
def test_request_tracker_increasing_ids_rtt_and_timeout():
    """RequestTracker assigns strictly increasing IDs, measures RTT, and detects 2.5 s timeouts."""
    tr = RequestTracker(reply_timeout=2.5)
    id1 = tr.register("sport", 7101, "SetFsmId", now=100.0)
    id2 = tr.register("arm", 7106, "ArmAction", now=100.0)
    assert id2 > id1

    rec = tr.resolve("sport", id1, 0, '{"data": 4}', now=100.045)
    assert rec is not None and rec["code"] == 0 and rec["rtt_ms"] == 45.0
    assert tr.check_timeouts(now=101.0) == []
    expired = tr.check_timeouts(now=102.6)
    assert len(expired) == 1 and expired[0]["id"] == id2 and expired[0]["status"] == "timeout"


@pytest.mark.req("REQ-006")
def test_latched_estop_blocks_unsafe_commands_until_released():
    """E-Stop latches and blocks Walk/Stand/Velocity/ZeroTorque, allowing only Damp/Sit/Lie/ReleaseArm."""
    s = SafetyInterlock()
    s.fsm_id = 601
    s.engage_estop("test", now=10.0)
    assert s.estop is True

    ok_vel, _, _ = s.check_velocity_command(0.3, 0.0, 0.0, now=10.1)
    assert not ok_vel
    ok_walk, _ = s.check_fsm_transition(601, confirmed=True, now=10.1)
    assert not ok_walk
    ok_zero, _ = s.check_fsm_transition(0, confirmed=True, now=10.1)
    assert not ok_zero
    ok_arm_wave, _ = s.check_action_command("arm_action", 26, now=10.1)
    assert not ok_arm_wave

    # Allowed safe actions while E-Stopped
    assert s.check_fsm_transition(1, now=10.1)[0] is True
    assert s.check_fsm_transition(3, now=10.1)[0] is True
    assert s.check_fsm_transition(803, confirmed=True, now=10.1)[0] is True
    assert s.check_action_command("arm_action", 99, now=10.1)[0] is True

    s.release_estop()
    assert s.estop is False
    assert s.check_fsm_transition(4, now=10.2)[0] is True


@pytest.mark.req("REQ-007")
def test_motion_gates_fsm_and_posture_gates_velocity():
    """Velocity is blocked outside {601,701,703}; non-emergency FSM/Dance is blocked while moving."""
    s = SafetyInterlock()
    s.fsm_id = 4  # Locked Stand
    ok, _, msg = s.check_velocity_command(0.2, 0.0, 0.0, now=10.0)
    assert not ok and "Walk" in msg

    s.fsm_id = 601
    ok, clamped, _ = s.check_velocity_command(0.3, 0.0, 0.0, now=10.0)
    assert ok and clamped == (0.3, 0.0, 0.0)

    # While moving, cannot switch to Sit (3) or Dance
    assert not s.check_fsm_transition(3, now=10.1)[0]
    assert not s.check_action_command("rc", "dance_1", confirmed=True, now=10.1)[0]
    # Emergency Damp (1) is ALWAYS allowed even while moving
    assert s.check_fsm_transition(1, now=10.1)[0]

    # Stop velocity, still blocked if odometry shows > 0.05 m/s
    s.check_velocity_command(0.0, 0.0, 0.0, now=10.2)
    s.update_odometry(0.12, 0.0, 0.0, now=10.25)
    assert not s.check_fsm_transition(3, now=10.3)[0]
    s.update_odometry(0.0, 0.0, 0.0, now=10.4)
    assert s.check_fsm_transition(3, now=10.45)[0]


@pytest.mark.req("REQ-008")
def test_confirmation_gates_on_hazardous_operations():
    """Zero Torque (0), Lie Down (803), ReleaseMode, Dance 1-4, Box Out/In, and ai_sport OFF require confirmed=True."""
    s = SafetyInterlock()
    s.fsm_id = 4
    assert not s.check_fsm_transition(0, confirmed=False)[0]
    assert s.check_fsm_transition(0, confirmed=True)[0]
    assert not s.check_fsm_transition(803, confirmed=False)[0]
    assert s.check_fsm_transition(803, confirmed=True)[0]
    assert not s.check_action_command("motion_release", None, confirmed=False)[0]
    assert s.check_action_command("motion_release", None, confirmed=True)[0]
    assert not s.check_action_command("rc", "dance_4", confirmed=False)[0]
    assert s.check_action_command("rc", "dance_4", confirmed=True)[0]
    assert not s.check_action_command("service_switch", ("ai_sport", False), confirmed=False)[0]
    assert s.check_action_command("service_switch", ("ai_sport", False), confirmed=True)[0]


@pytest.mark.req("REQ-009")
def test_external_fsm_sync_two_samples_and_blanking():
    """External FSM changes require 2 identical samples and ignore stale readings within 3.0 s of a sent command."""
    s = SafetyInterlock()
    s.fsm_id = 601
    s.mark_fsm_sent(3, req_id=55, now=100.0)
    s.on_fsm_response(55, 0)
    assert s.fsm_id == 3

    # Within 3.0 s blanking window: external reading of old FSM 601 is ignored
    assert s.sync_external_fsm(601, now=101.0) == (False, None)
    assert s.sync_external_fsm(601, now=102.0) == (False, None)
    assert s.fsm_id == 3

    # After 3.0 s: requires 2 consecutive identical samples
    assert s.sync_external_fsm(4, now=103.5) == (False, None)
    assert s.fsm_id == 3
    assert s.sync_external_fsm(4, now=104.0) == (True, 3)
    assert s.fsm_id == 4


@pytest.mark.req("REQ-010")
def test_velocity_clamping_deadman_watchdog_and_joystick_curve():
    """Velocity is clamped, dead-man watchdog triggers after 0.4 s with 3 retries, and stick curve shapes inputs."""
    s = SafetyInterlock(SafetyConfig(max_vx=0.8, max_vy=0.4, max_omega=0.8, teleop_timeout=0.4, stop_retry_period=0.3, max_stop_attempts=3))
    s.fsm_id = 601
    ok, clamped, _ = s.check_velocity_command(2.5, -1.2, 3.0, now=10.0)
    assert ok and clamped == (0.8, -0.4, 0.8)

    assert s.watchdog_tick(now=10.35) is None
    assert s.watchdog_tick(now=10.45) == "send_stop"
    s.mark_stop_sent(101, now=10.45)
    assert s.watchdog_tick(now=10.80) == "retry_stop"
    s.mark_stop_sent(102, now=10.80)
    assert s.watchdog_tick(now=11.15) == "retry_stop"
    s.mark_stop_sent(103, now=11.15)
    assert s.watchdog_tick(now=11.50) == "stop_failed"

    # Joystick dead zone & expo
    assert shape_joystick(0.11) == 0.0
    assert shape_joystick(-0.11) == 0.0
    assert 0.0 < shape_joystick(0.5) < 0.5
    assert shape_joystick(1.0) == 1.0


@pytest.mark.req("REQ-011")
def test_thermal_and_battery_hysteresis_alerts():
    """Thermal & BMS monitors trigger at thresholds and obey hysteresis before clearing."""
    tm = ThermalMonitor(warn_c=55.0, hot_c=75.0, hyst_c=3.0)
    assert tm.update([{"motor_id": 0, "motor_name": "Hip", "surface": 40, "winding": 42, "avg": 41, "motorstate": 0}]) == []
    ev = tm.update([{"motor_id": 0, "motor_name": "Hip", "surface": 52, "winding": 56, "avg": 54, "motorstate": 0}])
    assert ev[0][0] == "warn"
    # 53 C stays warn due to 3 C hysteresis (clears <= 52 C)
    assert tm.update([{"motor_id": 0, "motor_name": "Hip", "surface": 50, "winding": 53, "avg": 51.5, "motorstate": 0}]) == []
    ev_hot = tm.update([{"motor_id": 0, "motor_name": "Hip", "surface": 70, "winding": 76, "avg": 73, "motorstate": 8}])
    assert len(ev_hot) == 2 and tm.level == "hot" and 0 in tm.fault_ids

    bm = BatteryMonitor(warn_pct=20.0, crit_pct=10.0, hyst_pct=2.0, delta_warn_mv=80)
    assert bm.update({"soc": 20, "cell_delta_mv": 20})[0][0] == "warn"
    assert bm.update({"soc": 21, "cell_delta_mv": 20}) == []  # hysteresis holds warn until > 22%
    assert bm.update({"soc": 23, "cell_delta_mv": 95})[0][0] == "info"
    assert bm.imbalance_warn is True


@pytest.mark.req("REQ-006")
def test_dry_run_mode_allows_readonly_and_blocks_all_hardware_writes():
    """In --dry-run mode, read-only GET RPCs pass while every mutating write packet is suppressed."""
    from h2_monitor.controller import H2DashboardController
    from h2_monitor.transports.sim_transport import SimTransport

    tr = SimTransport()
    tx_calls = []
    rc_calls = []
    hand_calls = []

    orig_api = tr.send_api_request
    tr.send_api_request = lambda svc, aid, req_id, parameter="", noreply=False: (
        tx_calls.append((svc, aid, parameter)) or orig_api(svc, aid, req_id, parameter=parameter, noreply=noreply)
    )
    tr.send_rc_frame = lambda *args: rc_calls.append(args)
    tr.send_hand_positions = lambda *args: hand_calls.append(args) or True

    ctrl = H2DashboardController(transport=tr, dry_run=True)
    ctrl.start(start_threads=False)
    ctrl.safety.fsm_id = 601

    # Read-only query MUST be transmitted
    ro = ctrl._send_rpc("sport", 7001, "GetFsmId", "{}", bg_poll=True)
    assert ro["ok"] and not ro.get("dry_run")
    assert len(tx_calls) == 1 and tx_calls[0][:2] == ("sport", 7001)

    # All mutating actions MUST be intercepted with zero transport writes
    r_fsm = ctrl.cmd_set_fsm(4)
    r_arm = ctrl.cmd_arm_action(26)
    r_rc = ctrl.cmd_rc("kungfu_mode", confirmed=True)
    r_hand = ctrl.cmd_hand("both", preset="open")
    r_vel = ctrl.cmd_set_velocity(0.25, 0.0, 0.0)

    for res in (r_fsm, r_arm, r_rc, r_hand, r_vel):
        assert res["ok"] is True, res
        assert res["dry_run"] is True, res

    assert len(tx_calls) == 1  # still only the single read-only GetFsmId call
    assert rc_calls == []
    assert hand_calls == []
    ctrl.shutdown()
