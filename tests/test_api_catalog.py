"""Unit tests for the Unitree H2 API catalog, payload builders, and validators."""
from __future__ import annotations

import json
import pytest

from h2_monitor.api_catalog import (
    ARM_ACTIONS,
    ARM_API_EXECUTE_ACTION,
    ARM_API_GET_ACTION_LIST,
    H2_FSM_MODES,
    MS_API_CHECK_MODE,
    MS_API_RELEASE_MODE,
    MS_API_SELECT_MODE,
    RC_COMMANDS,
    RC_KEY_BITS,
    RS_API_GET_PKG_VERSION,
    RS_API_SERVICE_LIST,
    RS_API_SERVICE_SWITCH,
    SERVICES,
    SPORT_API_GET_AVAILABLE_FSM_IDS,
    SPORT_API_GET_FSM_ID,
    SPORT_API_SET_ARM_SDK_STATUS,
    SPORT_API_SET_FSM_ID,
    SPORT_API_SET_PUNCH_API,
    SPORT_API_SET_VELOCITY,
    VOICE_API_SET_RGB_LED,
    VOICE_API_SET_VOLUME,
    VOICE_API_TTS,
    build_arm_action_payload,
    build_led_payload,
    build_service_switch_payload,
    build_set_fsm_payload,
    build_tts_payload,
    build_velocity_payload,
    export_catalog,
    keys_to_mask,
)


@pytest.mark.req("REQ-003")
def test_sport_api_ids_and_fsm_modes_complete():
    """All verified H2 Sport/Loco API IDs (7001-7008, 7101-7109) and FSM modes are mapped."""
    assert SPORT_API_GET_FSM_ID == 7001
    assert SPORT_API_GET_AVAILABLE_FSM_IDS == 7008
    assert SPORT_API_SET_FSM_ID == 7101
    assert SPORT_API_SET_VELOCITY == 7105
    assert SPORT_API_SET_PUNCH_API == 7108
    assert SPORT_API_SET_ARM_SDK_STATUS == 7109
    assert {0, 1, 2, 3, 4, 601, 701, 703, 802, 803} <= set(H2_FSM_MODES.keys())
    assert json.loads(build_set_fsm_payload(601)) == {"data": 601}
    assert json.loads(build_velocity_payload(0.3, -0.1, 0.2, 1.0)) == {
        "velocity": [0.3, -0.1, 0.2],
        "duration": 1.0,
    }


@pytest.mark.req("REQ-004")
def test_arm_actions_and_rc_dance_catalog():
    """Arm action IDs 11-27 & 99, RC Dance 1-4 clearances, and Box sequences exist."""
    assert ARM_API_EXECUTE_ACTION == 7106
    assert ARM_API_GET_ACTION_LIST == 7107
    assert {11, 12, 13, 15, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 99} <= set(ARM_ACTIONS.keys())
    assert json.loads(build_arm_action_payload(26)) == {"data": 26}
    for d in ("dance_1", "dance_2", "dance_3", "dance_4", "kungfu_1", "kungfu_2", "kungfu_3", "kungfu_4"):
        assert d in RC_COMMANDS
        assert RC_COMMANDS[d]["confirm"] is True
        assert "clearance" in RC_COMMANDS[d]
    for m in ("regular_mode", "running_mode", "dance_mode", "kungfu_mode", "boxing_mode", "ballet_mode"):
        assert m in RC_COMMANDS
    assert keys_to_mask(["L2", "B"]) == (RC_KEY_BITS["L2"] | RC_KEY_BITS["B"])


@pytest.mark.req("REQ-005")
def test_vui_motion_switcher_and_robot_state_apis():
    """Voice, MotionSwitcher, and RobotState service topics and API IDs are properly defined."""
    assert set(SERVICES.keys()) == {"sport", "arm", "voice", "motion_switcher", "robot_state"}
    assert VOICE_API_TTS == 1001
    assert VOICE_API_SET_VOLUME == 1006
    assert VOICE_API_SET_RGB_LED == 1010
    assert (MS_API_CHECK_MODE, MS_API_SELECT_MODE, MS_API_RELEASE_MODE) == (1001, 1002, 1003)
    assert (RS_API_SERVICE_SWITCH, RS_API_SERVICE_LIST, RS_API_GET_PKG_VERSION) == (1001, 1003, 1006)
    assert json.loads(build_tts_payload(1, "hello", 1)) == {"index": 1, "text": "hello", "speaker_id": 1}
    assert json.loads(build_led_payload(10, 20, 30)) == {"R": 10, "G": 20, "B": 30}
    assert json.loads(build_service_switch_payload("ai_sport", True)) == {"name": "ai_sport", "switch": 1}


@pytest.mark.req("REQ-002", "REQ-003")
def test_dynamic_fsm_and_arm_action_discovery_export():
    """export_catalog merges dynamically discovered FSMs (7008) and Arm Actions (7107)."""
    cat = export_catalog(
        dynamic_fsms={905: "Custom Walk Demo"},
        dynamic_arm_actions=[{"id": 88, "name": "wave_custom"}],
    )
    fsm_ids = {f["id"]: f for f in cat["fsm_modes"]}
    assert 905 in fsm_ids and fsm_ids[905]["dynamic"] is True and fsm_ids[905]["allows_velocity"] is True
    arm_ids = {a["id"] for a in cat["arm_actions"]}
    assert 88 in arm_ids
