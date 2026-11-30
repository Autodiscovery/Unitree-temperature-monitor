"""
Configuration file for Unitree H2 EDU Status Monitor Dashboard.
Contains the 31-DoF motor mappings (verified against unitree_sdk2_python
example/h2/low_level/h2_ankle_swing_example.py, H2.urdf, and live H2 LowState),
motor groups, temperature thresholds, and server defaults.
"""

# Motor ID to human-readable name mapping for Unitree H2 (31 actuated joints)
MOTOR_NAMES = {
    # Left Leg (6 DoF)
    0: "Left Hip Pitch",
    1: "Left Hip Roll",
    2: "Left Hip Yaw",
    3: "Left Knee",
    4: "Left Ankle Roll",
    5: "Left Ankle Pitch",
    # Right Leg (6 DoF)
    6: "Right Hip Pitch",
    7: "Right Hip Roll",
    8: "Right Hip Yaw",
    9: "Right Knee",
    10: "Right Ankle Roll",
    11: "Right Ankle Pitch",
    # Waist (3 DoF)
    12: "Waist Yaw",
    13: "Waist Roll",
    14: "Waist Pitch",
    # Left Arm (7 DoF)
    15: "Left Shoulder Pitch",
    16: "Left Shoulder Roll",
    17: "Left Shoulder Yaw",
    18: "Left Elbow",
    19: "Left Wrist Roll",
    20: "Left Wrist Pitch",
    21: "Left Wrist Yaw",
    # Right Arm (7 DoF)
    22: "Right Shoulder Pitch",
    23: "Right Shoulder Roll",
    24: "Right Shoulder Yaw",
    25: "Right Elbow",
    26: "Right Wrist Roll",
    27: "Right Wrist Pitch",
    28: "Right Wrist Yaw",
    # Head (2 DoF)
    29: "Head Pitch",
    30: "Head Yaw",
}

# Motor ID to URDF child link name mapping (matches H2.urdf)
MOTOR_TO_MESH = {
    0: "left_hip_pitch_link",
    1: "left_hip_roll_link",
    2: "left_hip_yaw_link",
    3: "left_knee_link",
    4: "left_ankle_roll_link",
    5: "left_ankle_pitch_link",
    6: "right_hip_pitch_link",
    7: "right_hip_roll_link",
    8: "right_hip_yaw_link",
    9: "right_knee_link",
    10: "right_ankle_roll_link",
    11: "right_ankle_pitch_link",
    12: "waist_yaw_link",
    13: "waist_roll_link",
    14: "torso_link",
    15: "left_shoulder_pitch_link",
    16: "left_shoulder_roll_link",
    17: "left_shoulder_yaw_link",
    18: "left_elbow_link",
    19: "left_wrist_roll_link",
    20: "left_wrist_pitch_link",
    21: "left_wrist_yaw_link",
    22: "right_shoulder_pitch_link",
    23: "right_shoulder_roll_link",
    24: "right_shoulder_yaw_link",
    25: "right_elbow_link",
    26: "right_wrist_roll_link",
    27: "right_wrist_pitch_link",
    28: "right_wrist_yaw_link",
    29: "head_pitch_link",
    30: "head_yaw_link",
}

# Logical grouping of H2 motors for UI inspection
MOTOR_GROUPS = [
    {"id": "left_leg", "label": "Left Leg", "motors": [0, 1, 2, 3, 4, 5]},
    {"id": "right_leg", "label": "Right Leg", "motors": [6, 7, 8, 9, 10, 11]},
    {"id": "waist", "label": "Waist", "motors": [12, 13, 14]},
    {"id": "left_arm", "label": "Left Arm", "motors": [15, 16, 17, 18, 19, 20, 21]},
    {"id": "right_arm", "label": "Right Arm", "motors": [22, 23, 24, 25, 26, 27, 28]},
    {"id": "head", "label": "Head", "motors": [29, 30]},
]

NUM_MOTORS = 31

# Temperature color scale & thresholds (in Celsius)
TEMP_MIN = 20
TEMP_MAX = 100
TEMP_WARM_THRESHOLD = 45
TEMP_HOT_THRESHOLD = 65

# URDF configuration
URDF_FILENAME = "H2.urdf"
URDF_PATH = "assets/h2"

# Network configuration
DEFAULT_PORT = 8084
DEFAULT_HOST = "0.0.0.0"
DEFAULT_INTERFACE = "eth0"
