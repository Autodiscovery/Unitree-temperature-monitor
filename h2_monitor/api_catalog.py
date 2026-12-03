"""Verified Unitree H2 SDK2 / ROS 2 API catalog, payload builders, and validators.

Sources verified against:
  - unitree_sdk2 / unitree_sdk2py (h2_loco_api.hpp, g1_arm_action_api.py,
    g1_audio_api.py, motion_switcher_api.py, robot_state_api.py)
  - H2 Development Guide (sportservices interface, RPC, VuiClient, RobotStateClient,
    and RC reference card v1.0.3.1)
"""
from __future__ import annotations

import json
import math
from typing import Any

# ---------------------------------------------------------------------------
# Service & DDS / ROS 2 Topic Definitions
# ---------------------------------------------------------------------------
SERVICES: dict[str, dict[str, str]] = {
    "sport": {
        "name": "sport",
        "label": "Sport / Loco (H2)",
        "dds_req": "rt/api/sport/request",
        "dds_resp": "rt/api/sport/response",
        "ros_req": "/api/sport/request",
        "ros_resp": "/api/sport/response",
        "api_version": "1.0.0.0",
    },
    "arm": {
        "name": "arm",
        "label": "Arm Actions",
        "dds_req": "rt/api/arm/request",
        "dds_resp": "rt/api/arm/response",
        "ros_req": "/api/arm/request",
        "ros_resp": "/api/arm/response",
        "api_version": "1.0.0.14",
    },
    "voice": {
        "name": "voice",
        "label": "Audio / VUI & RGB LED",
        "dds_req": "rt/api/voice/request",
        "dds_resp": "rt/api/voice/response",
        "ros_req": "/api/voice/request",
        "ros_resp": "/api/voice/response",
        "api_version": "1.0.0.0",
    },
    "motion_switcher": {
        "name": "motion_switcher",
        "label": "Motion Switcher",
        "dds_req": "rt/api/motion_switcher/request",
        "dds_resp": "rt/api/motion_switcher/response",
        "ros_req": "/api/motion_switcher/request",
        "ros_resp": "/api/motion_switcher/response",
        "api_version": "1.0.0.1",
    },
    "robot_state": {
        "name": "robot_state",
        "label": "Robot State / Services",
        "dds_req": "rt/api/robot_state/request",
        "dds_resp": "rt/api/robot_state/response",
        "ros_req": "/api/robot_state/request",
        "ros_resp": "/api/robot_state/response",
        "api_version": "1.0.0.2",
    },
}

# ---------------------------------------------------------------------------
# Exact API IDs
# ---------------------------------------------------------------------------
# Sport / Loco (service="sport")
SPORT_API_GET_FSM_ID = 7001
SPORT_API_GET_FSM_MODE = 7002
SPORT_API_GET_BALANCE_MODE = 7003
SPORT_API_GET_SWING_HEIGHT = 7004
SPORT_API_GET_STAND_HEIGHT = 7005
SPORT_API_GET_PHASE = 7006  # deprecated
SPORT_API_GET_ARM_SDK_STATUS = 7007
SPORT_API_GET_AVAILABLE_FSM_IDS = 7008

SPORT_API_SET_FSM_ID = 7101
SPORT_API_SET_BALANCE_MODE = 7102
SPORT_API_SET_SWING_HEIGHT = 7103
SPORT_API_SET_STAND_HEIGHT = 7104
SPORT_API_SET_VELOCITY = 7105
SPORT_API_SET_ARM_TASK = 7106
SPORT_API_SET_SPEED_MODE = 7107
SPORT_API_SET_PUNCH_API = 7108
SPORT_API_SET_ARM_SDK_STATUS = 7109

SPORT_GET_IDS = {
    7001: "GetFsmId",
    7002: "GetFsmMode",
    7003: "GetBalanceMode",
    7004: "GetSwingHeight",
    7005: "GetStandHeight",
    7006: "GetPhase (deprecated)",
    7007: "GetArmSdkStatus",
    7008: "GetAvailableFsmIds",
}
SPORT_SET_IDS = {
    7101: "SetFsmId",
    7102: "SetBalanceMode",
    7103: "SetSwingHeight",
    7104: "SetStandHeight",
    7105: "SetVelocity",
    7106: "SetArmTask",
    7107: "SetSpeedMode",
    7108: "SetPunchApi",
    7109: "SetArmSdkStatus",
}

# Arm Action (service="arm")
ARM_API_EXECUTE_ACTION = 7106
ARM_API_GET_ACTION_LIST = 7107

# Audio / VUI (service="voice")
VOICE_API_TTS = 1001
VOICE_API_ASR = 1002
VOICE_API_START_PLAY = 1003
VOICE_API_STOP_PLAY = 1004
VOICE_API_GET_VOLUME = 1005
VOICE_API_SET_VOLUME = 1006
VOICE_API_SET_RGB_LED = 1010

# Motion Switcher (service="motion_switcher")
MS_API_CHECK_MODE = 1001
MS_API_SELECT_MODE = 1002
MS_API_RELEASE_MODE = 1003
MS_API_SET_SILENT = 1004
MS_API_GET_SILENT = 1005

# Robot State (service="robot_state")
RS_API_SERVICE_SWITCH = 1001
RS_API_REPORT_FREQ = 1002
RS_API_SERVICE_LIST = 1003
RS_API_LOWPOWER_SWITCH = 1004
RS_API_LOWPOWER_STATUS = 1005
RS_API_GET_PKG_VERSION = 1006

# ---------------------------------------------------------------------------
# H2 FSM Modes (API 7101 SetFsmId / 7001 GetFsmId / 7008 GetAvailableFsmIds)
# ---------------------------------------------------------------------------
H2_FSM_MODES: dict[int, dict[str, Any]] = {
    0: {
        "id": 0,
        "name": "Zero Torque",
        "short": "Zero",
        "category": "safety",
        "tone": "danger",
        "allows_velocity": False,
        "requires_still": True,
        "confirm": True,
        "allowed_during_estop": False,
        "note": "Drops all motor torque immediately (use only when supported/hanging).",
    },
    1: {
        "id": 1,
        "name": "Damp",
        "short": "Damp",
        "category": "safety",
        "tone": "warn",
        "allows_velocity": False,
        "requires_still": False,
        "confirm": False,
        "allowed_during_estop": True,
        "note": "Passive compliant damping; safe stop state.",
    },
    2: {
        "id": 2,
        "name": "Squat",
        "short": "Squat",
        "category": "posture",
        "tone": "amber",
        "allows_velocity": False,
        "requires_still": True,
        "confirm": False,
        "allowed_during_estop": False,
        "note": "Low squat posture; velocity commands disabled.",
    },
    3: {
        "id": 3,
        "name": "Sit",
        "short": "Sit",
        "category": "posture",
        "tone": "amber",
        "allows_velocity": False,
        "requires_still": True,
        "confirm": False,
        "allowed_during_estop": True,
        "note": "Seated rest posture; safe during E-Stop.",
    },
    4: {
        "id": 4,
        "name": "Locked Stand",
        "short": "Locked",
        "category": "posture",
        "tone": "amber",
        "allows_velocity": False,
        "requires_still": True,
        "confirm": False,
        "allowed_during_estop": False,
        "note": "Ready / locked standing posture (no balancing or walking).",
    },
    601: {
        "id": 601,
        "name": "Walk / Run Locomotion",
        "short": "Walk",
        "category": "loco",
        "tone": "ok",
        "allows_velocity": True,
        "requires_still": True,
        "confirm": False,
        "allowed_during_estop": False,
        "note": "Main locomotion controller; upper limbs coordinated by controller.",
    },
    701: {
        "id": 701,
        "name": "Standard Locomotion",
        "short": "Std Loco",
        "category": "loco",
        "tone": "ok",
        "allows_velocity": True,
        "requires_still": True,
        "confirm": False,
        "allowed_during_estop": False,
        "note": "ai_sport >= 2.5.4.11; upper limbs free for Arm SDK / Arm Actions.",
    },
    703: {
        "id": 703,
        "name": "Standard Locomotion (Legacy)",
        "short": "Loco 703",
        "category": "loco",
        "tone": "ok",
        "allows_velocity": True,
        "requires_still": True,
        "confirm": False,
        "allowed_during_estop": False,
        "note": "ai_sport < 2.5.4.11; upper limbs free for Arm SDK / Arm Actions.",
    },
    802: {
        "id": 802,
        "name": "Stand Up (Recovery)",
        "short": "StandUp",
        "category": "posture",
        "tone": "info",
        "allows_velocity": False,
        "requires_still": True,
        "confirm": False,
        "allowed_during_estop": False,
        "note": "Stand up from lying/squat (ai_sport >= 2.5.4.88).",
    },
    803: {
        "id": 803,
        "name": "Lie Down",
        "short": "Lie Down",
        "category": "posture",
        "tone": "danger",
        "allows_velocity": False,
        "requires_still": True,
        "confirm": True,
        "allowed_during_estop": True,
        "note": "Controlled lie-down sequence (ai_sport >= 2.5.4.88); ensure clear floor.",
    },
}

DEFAULT_LOCOMOTION_FSMS: frozenset[int] = frozenset({601, 701, 703})

BALANCE_MODES: dict[int, str] = {
    0: "Balance Stand (stop stepping when stationary)",
    1: "Continuous Gait (keep stepping in place)",
}

SPEED_MODES: dict[int, str] = {
    0: "Low / Gentle",
    1: "Normal",
    2: "High / Dynamic",
}

SPORT_ARM_TASKS: dict[int, dict[str, Any]] = {
    0: {"id": 0, "label": "Wave Hand", "note": "Sport task 0 (in-place wave)"},
    1: {"id": 1, "label": "Wave Hand + Turn", "note": "Sport task 1 (wave while turning)"},
    2: {"id": 2, "label": "Shake Hand (Extend)", "note": "Sport task 2 (reach out)"},
    3: {"id": 3, "label": "Shake Hand (Retract)", "note": "Sport task 3 (withdraw)"},
}

# ---------------------------------------------------------------------------
# Arm Action API (service="arm", 7106 ExecuteAction, 7107 GetActionList)
# ---------------------------------------------------------------------------
ARM_ACTIONS: dict[int, dict[str, Any]] = {
    11: {"id": 11, "name": "two-hand kiss", "label": "Two-Hand Kiss", "category": "social"},
    12: {"id": 12, "name": "left kiss", "label": "Left Kiss", "category": "social"},
    13: {"id": 13, "name": "right kiss", "label": "Right Kiss", "category": "social"},
    15: {"id": 15, "name": "hands up", "label": "Hands Up", "category": "gesture"},
    17: {"id": 17, "name": "clap", "label": "Clap", "category": "social"},
    18: {"id": 18, "name": "high five", "label": "High Five", "category": "social"},
    19: {"id": 19, "name": "hug", "label": "Hug", "category": "social"},
    20: {"id": 20, "name": "heart", "label": "Heart", "category": "social"},
    21: {"id": 21, "name": "right heart", "label": "Right Heart", "category": "social"},
    22: {"id": 22, "name": "reject", "label": "Reject", "category": "gesture"},
    23: {"id": 23, "name": "right hand up", "label": "Right Hand Up", "category": "gesture"},
    24: {"id": 24, "name": "x-ray", "label": "X-Ray Pose", "category": "gesture"},
    25: {"id": 25, "name": "face wave", "label": "Face Wave", "category": "social"},
    26: {"id": 26, "name": "high wave", "label": "High Wave", "category": "social"},
    27: {"id": 27, "name": "shake hand", "label": "Shake Hand", "category": "social"},
    99: {"id": 99, "name": "release arm", "label": "Release Arm", "category": "safety"},
}

LED_PRESETS: list[dict[str, Any]] = [
    {"id": "off", "label": "Off", "r": 0, "g": 0, "b": 0},
    {"id": "ok_green", "label": "Ready Green", "r": 16, "g": 220, "b": 90},
    {"id": "cyan", "label": "Autodiscovery Cyan", "r": 56, "g": 189, "b": 248},
    {"id": "amber", "label": "Caution Amber", "r": 245, "g": 158, "b": 11},
    {"id": "red", "label": "Alert Red", "r": 239, "g": 68, "b": 68},
    {"id": "white", "label": "White", "r": 255, "g": 255, "b": 255},
]

KNOWN_SERVICES: list[dict[str, Any]] = [
    {"name": "ai_sport", "label": "Main Motion Control", "protected": False},
    {"name": "basic_service", "label": "Basic Service (Protected)", "protected": True},
    {"name": "g1_arm_example", "label": "Upper Limb Motion Service", "protected": False},
    {"name": "vui_service", "label": "Audio & Lighting Control", "protected": False},
    {"name": "unitree_slam", "label": "Navigation / SLAM Service", "protected": False},
    {"name": "Video Hub", "label": "App-side Video Hub", "protected": False},
    {"name": "Stereo Patch PC1", "label": "Stereo Vision Interface", "protected": False},
]

# ---------------------------------------------------------------------------
# Virtual RC Controller (rt/wirelesscontroller) — H2 RC Card v1.0.3.1
# ---------------------------------------------------------------------------
RC_KEY_BITS: dict[str, int] = {
    "R1": 1 << 0,
    "L1": 1 << 1,
    "START": 1 << 2,
    "SELECT": 1 << 3,
    "R2": 1 << 4,
    "L2": 1 << 5,
    "F1": 1 << 6,
    "F2": 1 << 7,
    "A": 1 << 8,
    "B": 1 << 9,
    "X": 1 << 10,
    "Y": 1 << 11,
    "UP": 1 << 12,
    "RIGHT": 1 << 13,
    "DOWN": 1 << 14,
    "LEFT": 1 << 15,
}

RC_COMMANDS: dict[str, dict[str, Any]] = {
    "zero_moment": {
        "label": "Zero Moment",
        "combo": "L2 + Y",
        "keys": ["L2", "Y"],
        "mode": "short",
        "category": "mode",
        "confirm": True,
        "requires_still": True,
        "note": "Drops all motor torque immediately.",
    },
    "damping": {
        "label": "Damping",
        "combo": "L2 + B",
        "keys": ["L2", "B"],
        "mode": "short",
        "category": "mode",
        "priority": "estop",
        "requires_still": False,
        "note": "Enters safe passive damping mode.",
    },
    "damping_protect": {
        "label": "Damping Protection (5s)",
        "combo": "L2 + B (5s)",
        "keys": ["L2", "B"],
        "mode": "long_5s",
        "category": "mode",
        "priority": "estop",
        "requires_still": False,
        "note": "Long-press 5 s in motion mode to enter damping protection.",
    },
    "locked_standing": {
        "label": "Locked Standing",
        "combo": "L2 + Up",
        "keys": ["L2", "UP"],
        "mode": "short",
        "category": "mode",
        "requires_still": True,
        "note": "Requires manual assistance when hanging.",
    },
    "lie_stand": {
        "label": "Lie <-> Stand",
        "combo": "L2 + X",
        "keys": ["L2", "X"],
        "mode": "short",
        "category": "mode",
        "confirm": True,
        "requires_still": True,
        "note": "Toggle between lying down and standing.",
    },
    "box_out": {
        "label": "Box Out",
        "combo": "L1 + Up (2s)",
        "keys": ["L1", "UP"],
        "mode": "long_2s",
        "category": "box",
        "confirm": True,
        "requires_still": True,
        "note": "Hold 2 s to start Box Out sequence.",
    },
    "box_in": {
        "label": "Box In",
        "combo": "L1 + Down (2s)",
        "keys": ["L1", "DOWN"],
        "mode": "long_2s",
        "category": "box",
        "confirm": True,
        "requires_still": True,
        "note": "Hold 2 s to start Box In sequence.",
    },
    "box_prev": {
        "label": "Step Previous",
        "combo": "2x START",
        "keys": ["START"],
        "mode": "double_click",
        "category": "box",
        "requires_still": True,
        "note": "Box Out/In previous step.",
    },
    "box_next": {
        "label": "Step Next",
        "combo": "2x SELECT",
        "keys": ["SELECT"],
        "mode": "double_click",
        "category": "box",
        "requires_still": True,
        "note": "Box Out/In next step.",
    },
    "running_mode": {
        "label": "Running Mode",
        "combo": "R2 + A (2s)",
        "keys": ["R2", "A"],
        "mode": "long_2s",
        "category": "motion",
        "requires_still": True,
        "note": "Hold 2 s. Requires manual assistance to stand upright.",
    },
    "regular_mode": {
        "label": "Regular Mode",
        "combo": "R1 + Y (2s)",
        "keys": ["R1", "Y"],
        "mode": "long_2s",
        "category": "motion",
        "requires_still": True,
        "note": "Hold 2 s. Standard walking & interactive motions.",
    },
    "dance_mode": {
        "label": "Dance Mode",
        "combo": "R1 + B (2s)",
        "keys": ["R1", "B"],
        "mode": "long_2s",
        "category": "motion",
        "requires_still": True,
        "note": "Hold 2 s. Required before Dance 1-4 movements.",
    },
    "kungfu_mode": {
        "label": "Kung Fu Mode",
        "combo": "L1 + R1 + A (2s)",
        "keys": ["L1", "R1", "A"],
        "mode": "long_2s",
        "category": "motion",
        "requires_still": True,
        "note": "Hold 2 s. Enter martial arts / Kung Fu performance mode.",
    },
    "boxing_mode": {
        "label": "Boxing / Combat Mode",
        "combo": "L1 + R1 + B (2s)",
        "keys": ["L1", "R1", "B"],
        "mode": "long_2s",
        "category": "motion",
        "requires_still": True,
        "note": "Hold 2 s. Guard stance & punch/combat mode.",
    },
    "ballet_mode": {
        "label": "Ballet / Expressive Mode",
        "combo": "L1 + R1 + X (2s)",
        "keys": ["L1", "R1", "X"],
        "mode": "long_2s",
        "category": "motion",
        "requires_still": True,
        "note": "Hold 2 s. Expressive balance & showcase mode.",
    },
    "kungfu_1": {
        "label": "Kung Fu: Palm Strike",
        "combo": "R2 + Up",
        "keys": ["R2", "UP"],
        "mode": "short",
        "category": "kungfu",
        "confirm": True,
        "requires_still": True,
        "clearance": "Fwd 1.5 m",
        "note": "Requires Kung Fu Mode. Floor clearance: fwd 1.5 m.",
    },
    "kungfu_2": {
        "label": "Kung Fu: High Kick",
        "combo": "R2 + Down",
        "keys": ["R2", "DOWN"],
        "mode": "short",
        "category": "kungfu",
        "confirm": True,
        "requires_still": True,
        "clearance": "Fwd 1.8 m",
        "note": "Requires Kung Fu Mode. Floor clearance: fwd 1.8 m.",
    },
    "kungfu_3": {
        "label": "Kung Fu: Horse Stance",
        "combo": "R2 + Left",
        "keys": ["R2", "LEFT"],
        "mode": "short",
        "category": "kungfu",
        "confirm": True,
        "requires_still": True,
        "clearance": "Radius 1.0 m",
        "note": "Requires Kung Fu Mode. Wide stance & double guard.",
    },
    "kungfu_4": {
        "label": "Kung Fu: Spin Combo",
        "combo": "R2 + Right",
        "keys": ["R2", "RIGHT"],
        "mode": "short",
        "category": "kungfu",
        "confirm": True,
        "requires_still": True,
        "clearance": "Radius 2.0 m",
        "note": "Requires Kung Fu Mode. Floor clearance: radius 2.0 m.",
    },
    "dance_1": {
        "label": "Dance 1",
        "combo": "R1 + Up",
        "keys": ["R1", "UP"],
        "mode": "short",
        "category": "dance",
        "confirm": True,
        "requires_still": True,
        "clearance": "Back 0.6 m",
        "note": "Requires Dance Mode. Floor clearance: back 0.6 m.",
    },
    "dance_2": {
        "label": "Dance 2",
        "combo": "R1 + Down",
        "keys": ["R1", "DOWN"],
        "mode": "short",
        "category": "dance",
        "confirm": True,
        "requires_still": True,
        "clearance": "Left 0.6 m, Forward 1.0 m",
        "note": "Requires Dance Mode. Floor clearance: left 0.6 m, forward 1.0 m.",
    },
    "dance_3": {
        "label": "Dance 3",
        "combo": "R1 + Left",
        "keys": ["R1", "LEFT"],
        "mode": "short",
        "category": "dance",
        "confirm": True,
        "requires_still": True,
        "clearance": "Right 1.6 m, Back 0.6 m",
        "note": "Requires Dance Mode. Floor clearance: right 1.6 m, back 0.6 m.",
    },
    "dance_4": {
        "label": "Dance 4",
        "combo": "R1 + Right",
        "keys": ["R1", "RIGHT"],
        "mode": "short",
        "category": "dance",
        "confirm": True,
        "requires_still": True,
        "clearance": "Fwd 0.5 m, Back 1.2 m, Right 1.8 m",
        "note": "Requires Dance Mode. Floor clearance: fwd 0.5 m, back 1.2 m, right 1.8 m.",
    },
    "dance_estop": {
        "label": "Dance E-Stop",
        "combo": "2x START",
        "keys": ["START"],
        "mode": "double_click",
        "category": "dance",
        "priority": "estop",
        "requires_still": False,
        "note": "Emergency-stop motion during dance.",
    },
    "handshake": {
        "label": "Handshake",
        "combo": "SELECT + A",
        "keys": ["SELECT", "A"],
        "mode": "short",
        "category": "interactional",
        "arm_action_id": 27,
        "requires_still": False,
    },
    "wave_hand": {
        "label": "Wave Hand",
        "combo": "SELECT + Y",
        "keys": ["SELECT", "Y"],
        "mode": "short",
        "category": "interactional",
        "arm_action_id": 26,
        "requires_still": False,
    },
    "reject": {
        "label": "Reject",
        "combo": "SELECT + X",
        "keys": ["SELECT", "X"],
        "mode": "short",
        "category": "interactional",
        "arm_action_id": 22,
        "requires_still": False,
    },
    "face_wave": {
        "label": "Face Wave",
        "combo": "2x Y",
        "keys": ["Y"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 25,
        "requires_still": False,
    },
    "right_kiss": {
        "label": "Right Kiss",
        "combo": "2x X",
        "keys": ["X"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 13,
        "requires_still": False,
    },
    "clap": {
        "label": "Clap",
        "combo": "2x A",
        "keys": ["A"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 17,
        "requires_still": False,
    },
    "right_raise": {
        "label": "Right Raise",
        "combo": "2x B",
        "keys": ["B"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 23,
        "requires_still": False,
    },
    "flex_left": {
        "label": "Flex Left",
        "combo": "2x Left",
        "keys": ["LEFT"],
        "mode": "double_click",
        "category": "interactional",
        "requires_still": True,
    },
    "flex_right": {
        "label": "Flex Right",
        "combo": "2x Right",
        "keys": ["RIGHT"],
        "mode": "double_click",
        "category": "interactional",
        "requires_still": True,
    },
    "release": {
        "label": "Release / Stop Interactive",
        "combo": "2x Down",
        "keys": ["DOWN"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 99,
        "priority": "estop",
        "requires_still": False,
    },
    "stepping_standing": {
        "label": "Stepping / Standing",
        "combo": "START",
        "keys": ["START"],
        "mode": "short",
        "category": "interactional",
        "requires_still": False,
    },
}

# ---------------------------------------------------------------------------
# BrainCo Revo2 Dexterous Hands
# ---------------------------------------------------------------------------
BRAINCO_FINGER_NAMES: list[str] = ["Thumb", "Thumb Aux", "Index", "Middle", "Ring", "Pinky"]

BRAINCO_PRESETS: dict[str, dict[str, Any]] = {
    "open": {"label": "Open", "positions": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]},
    "relaxed": {"label": "Relaxed", "positions": [0.25, 0.35, 0.30, 0.35, 0.40, 0.45]},
    "fist": {
        "label": "Fist",
        "positions": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        "stages": [[0.0, 0.90, 1.0, 1.0, 1.0, 1.0], [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]],
        "stage_delay": 0.32,
    },
    "pinch": {"label": "Pinch", "positions": [0.65, 0.85, 0.72, 0.0, 0.0, 0.0]},
    "point": {"label": "Point", "positions": [0.75, 0.85, 0.0, 1.0, 1.0, 1.0]},
    "peace": {"label": "Peace (V)", "positions": [0.75, 0.85, 0.0, 0.0, 1.0, 1.0]},
    "thumbs_up": {"label": "Thumbs Up", "positions": [0.0, 0.0, 1.0, 1.0, 1.0, 1.0]},
    "ok": {"label": "OK Sign", "positions": [0.62, 0.85, 0.68, 0.0, 0.0, 0.0]},
    "grip": {"label": "Handshake Grip", "positions": [0.40, 0.60, 0.55, 0.60, 0.65, 0.65]},
}

# ---------------------------------------------------------------------------
# Unitree SDK2 / H2 Error Codes
# ---------------------------------------------------------------------------
ERROR_CODES: dict[int, str] = {
    0: "OK",
    3001: "RPC_ERR_UNKNOWN",
    3102: "RPC_ERR_CLIENT_SEND",
    3103: "RPC_ERR_CLIENT_API_NOT_REG",
    3104: "RPC_ERR_CLIENT_API_TIMEOUT",
    3105: "RPC_ERR_CLIENT_API_NOT_MATCH",
    3106: "RPC_ERR_CLIENT_API_DATA",
    3107: "RPC_ERR_CLIENT_LEASE_INVALID",
    3201: "RPC_ERR_SERVER_SEND",
    3202: "RPC_ERR_SERVER_INTERNAL",
    3203: "RPC_ERR_SERVER_API_NOT_IMPL",
    3204: "RPC_ERR_SERVER_API_PARAMETER",
    3205: "RPC_ERR_SERVER_LEASE_DENIED",
    5201: "ROBOT_STATE_ERR_SERVICE_SWITCH",
    5202: "ROBOT_STATE_ERR_SERVICE_PROTECTED",
    7001: "MS_ERR_PARAM",
    7002: "MS_ERR_BUSY",
    7004: "MS_ERR_UNSUPPORTED_MODE",
    7005: "MS_ERR_INTERNAL",
    7006: "MS_ERR_CHECK",
    7007: "MS_ERR_SWITCH",
    7008: "MS_ERR_RELEASE",
    7301: "LOCO_ERR_LOCOSTATE_NOT_AVAILABLE",
    7302: "LOCO_ERR_INVALID_FSM_ID",
    7303: "LOCO_ERR_INVALID_TASK_ID",
}


def decode_error_code(code: int) -> str:
    """Return human-readable Unitree SDK2 error description."""
    return ERROR_CODES.get(int(code), f"ERR_{code}")


# ---------------------------------------------------------------------------
# Validation & Payload Builders
# ---------------------------------------------------------------------------
def validate_finite_float(val: Any, name: str, lo: float | None = None, hi: float | None = None) -> float:
    """Parse val as finite float and enforce optional inclusive bounds."""
    if isinstance(val, bool):
        raise ValueError(f"{name} must be a finite number, not bool")
    try:
        num = float(val)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(num):
        raise ValueError(f"{name} must not be NaN or Inf")
    if lo is not None and num < lo:
        raise ValueError(f"{name}={num} below minimum {lo}")
    if hi is not None and num > hi:
        raise ValueError(f"{name}={num} above maximum {hi}")
    return num


def validate_int(val: Any, name: str, lo: int | None = None, hi: int | None = None) -> int:
    """Parse val as integer (rejecting booleans/floats) and enforce bounds."""
    if isinstance(val, bool) or isinstance(val, float):
        raise ValueError(f"{name} must be an integer")
    try:
        num = int(val)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be an integer") from exc
    if lo is not None and num < lo:
        raise ValueError(f"{name}={num} below minimum {lo}")
    if hi is not None and num > hi:
        raise ValueError(f"{name}={num} above maximum {hi}")
    return num


def keys_to_mask(key_names: list[str] | tuple[str, ...] | None) -> int:
    """Convert RC button names to 16-bit xKeySwitchUnion bitmask."""
    mask = 0
    for k in key_names or ():
        mask |= RC_KEY_BITS.get(str(k).upper(), 0)
    return mask & 0xFFFF


def build_set_fsm_payload(fsm_id: int) -> str:
    return json.dumps({"data": int(fsm_id)})


def build_balance_mode_payload(mode: int) -> str:
    return json.dumps({"data": int(mode)})


def build_swing_height_payload(height: float) -> str:
    return json.dumps({"data": round(validate_finite_float(height, "swing_height", 0.0, 0.5), 4)})


def build_stand_height_payload(height: float) -> str:
    return json.dumps({"data": round(validate_finite_float(height, "stand_height", -0.5, 1.5), 4)})


def build_velocity_payload(vx: float, vy: float, omega: float, duration: float = 1.0) -> str:
    return json.dumps({
        "velocity": [
            round(validate_finite_float(vx, "vx"), 4),
            round(validate_finite_float(vy, "vy"), 4),
            round(validate_finite_float(omega, "omega"), 4),
        ],
        "duration": round(validate_finite_float(duration, "duration", 0.05, 864000.0), 3),
    })


def build_arm_task_payload(task_id: int) -> str:
    return json.dumps({"data": int(task_id)})


def build_speed_mode_payload(speed_mode: int) -> str:
    return json.dumps({"data": validate_int(speed_mode, "speed_mode", 0, 10)})


def build_punch_payload(params: list[float]) -> str:
    if not isinstance(params, (list, tuple)) or not (1 <= len(params) <= 16):
        raise ValueError("punch params must be a list of 1..16 finite floats")
    clean = [round(validate_finite_float(x, f"punch[{i}]", -10.0, 10.0), 4) for i, x in enumerate(params)]
    return json.dumps({"data": clean})


def build_arm_sdk_payload(enabled: bool) -> str:
    return json.dumps({"data": bool(enabled)})


def build_arm_action_payload(action_id: int) -> str:
    return json.dumps({"data": int(action_id)})


def build_tts_payload(index: int, text: str, speaker_id: int) -> str:
    clean = str(text or "").strip()
    if not clean:
        raise ValueError("TTS text must not be empty")
    if len(clean) > 400:
        raise ValueError("TTS text exceeds 400 characters")
    spk = validate_int(speaker_id, "speaker_id", 0, 1)
    return json.dumps({"index": int(index), "text": clean, "speaker_id": spk})


def build_volume_payload(volume: int) -> str:
    return json.dumps({"volume": validate_int(volume, "volume", 0, 100)})


def build_led_payload(r: int, g: int, b: int) -> str:
    return json.dumps({
        "R": validate_int(r, "R", 0, 255),
        "G": validate_int(g, "G", 0, 255),
        "B": validate_int(b, "B", 0, 255),
    })


def build_motion_select_payload(name: str) -> str:
    clean = str(name or "").strip()
    if not clean or len(clean) > 64:
        raise ValueError("mode name must be 1..64 characters")
    return json.dumps({"name": clean})


def build_service_switch_payload(name: str, switch: bool) -> str:
    clean = str(name or "").strip()
    if not clean or len(clean) > 64:
        raise ValueError("service name must be 1..64 characters")
    return json.dumps({"name": clean, "switch": 1 if switch else 0})


def export_catalog(
    dynamic_fsms: dict[int, str] | None = None,
    dynamic_arm_actions: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Build complete serializable H2 API + RC + Hand catalog for /api/catalog."""
    fsm_list = [dict(spec, dynamic=False) for spec in H2_FSM_MODES.values()]
    known_ids = {f["id"] for f in fsm_list}
    for fid, fname in sorted((dynamic_fsms or {}).items()):
        if fid not in known_ids:
            is_loco = any(k in fname.lower() for k in ("walk", "run", "loco", "move"))
            fsm_list.append({
                "id": int(fid),
                "name": str(fname),
                "short": str(fname)[:12],
                "category": "loco" if is_loco else "discovered",
                "tone": "info",
                "allows_velocity": is_loco,
                "requires_still": True,
                "confirm": False,
                "allowed_during_estop": False,
                "dynamic": True,
                "note": f"Discovered via sport API {SPORT_API_GET_AVAILABLE_FSM_IDS}.",
            })

    arm_list = [dict(v, dynamic=False) for v in ARM_ACTIONS.values()]
    known_arm = {a["id"] for a in arm_list}
    for item in dynamic_arm_actions or []:
        aid = int(item.get("id", -1))
        if aid >= 0 and aid not in known_arm:
            arm_list.append({
                "id": aid,
                "name": str(item.get("name", f"action_{aid}")),
                "label": str(item.get("name", f"Action {aid}")),
                "category": "discovered",
                "dynamic": True,
            })

    return {
        "services": SERVICES,
        "sport_api": {"get": SPORT_GET_IDS, "set": SPORT_SET_IDS},
        "fsm_modes": fsm_list,
        "balance_modes": [{"id": k, "label": v} for k, v in BALANCE_MODES.items()],
        "speed_modes": [{"id": k, "label": v} for k, v in SPEED_MODES.items()],
        "sport_arm_tasks": list(SPORT_ARM_TASKS.values()),
        "arm_actions": arm_list,
        "led_presets": LED_PRESETS,
        "known_services": KNOWN_SERVICES,
        "rc_commands": RC_COMMANDS,
        "rc_key_bits": RC_KEY_BITS,
        "hand_presets": {
            k: {"label": v["label"], "positions": v["positions"]}
            for k, v in BRAINCO_PRESETS.items()
        },
        "finger_names": BRAINCO_FINGER_NAMES,
        "error_codes": ERROR_CODES,
    }
