"""Closed-loop Unitree H2 humanoid simulator for pre-hardware testing.

Simulates:
  - All 31 H2 joints (pose transitions for ZeroTorque, Damp, Squat, Sit,
    Locked Stand, Walk/Run, Std Loco, LieDown, Arm Actions 11-27, Dance 1-4, Punch)
  - Coupled motor winding/surface thermal & 18S BMS SoC/current/cell-delta physics
  - Dual IMUs (pelvis & torso) and 2D/3D odometry integration
  - All 5 Unitree RPC services with authentic API IDs and error codes
  - BrainCo Revo2 left/right hands & VUI (TTS, volume, RGB LED, ASR)
  - Programmatic fault injection (overheat, motor fault, low/critical battery,
    cell imbalance, API timeout, external RC FSM override)
"""
from __future__ import annotations

import json
import math
import time
from threading import Lock
from typing import Any

from config_h2 import MOTOR_NAMES, MOTOR_TO_MESH, NUM_MOTORS
from .api_catalog import (
    ARM_ACTIONS,
    BRAINCO_FINGER_NAMES,
    H2_FSM_MODES,
    KNOWN_SERVICES,
    SPORT_API_GET_ARM_SDK_STATUS,
    SPORT_API_GET_AVAILABLE_FSM_IDS,
    SPORT_API_GET_BALANCE_MODE,
    SPORT_API_GET_FSM_ID,
    SPORT_API_GET_FSM_MODE,
    SPORT_API_GET_PHASE,
    SPORT_API_GET_STAND_HEIGHT,
    SPORT_API_GET_SWING_HEIGHT,
    SPORT_API_SET_ARM_SDK_STATUS,
    SPORT_API_SET_ARM_TASK,
    SPORT_API_SET_BALANCE_MODE,
    SPORT_API_SET_FSM_ID,
    SPORT_API_SET_PUNCH_API,
    SPORT_API_SET_SPEED_MODE,
    SPORT_API_SET_STAND_HEIGHT,
    SPORT_API_SET_SWING_HEIGHT,
    SPORT_API_SET_VELOCITY,
)


def _canted_hip_ik(theta: float, side: int) -> tuple[float, float, float]:
    """Decompose pure sagittal hip pitch `theta` across H2's ±30 deg canted hip frame.

    Args:
        theta: Desired sagittal hip flexion angle in radians (negative = flex forward).
        side: -1 for left hip (URDF rpy="-0.5236 0 0"), +1 for right hip ("+0.5236 0 0").
    Returns:
        `(q_hip_pitch, q_hip_roll, q_hip_yaw)` keeping the thigh aligned in the sagittal plane.
    """
    alpha = side * 0.5236
    ca, sa = math.cos(-alpha), math.sin(-alpha)
    ct, st = math.cos(theta), math.sin(theta)
    # M = R_x(-alpha) * R_y(theta)
    m02 = st
    m10 = sa * st
    m11 = ca
    m12 = -sa * ct
    m22 = ca * ct
    phi = math.asin(max(-1.0, min(1.0, -m12)))
    q_r = phi + alpha
    q_p = math.atan2(m02, m22)
    q_y = math.atan2(m10, m11)
    return (q_p, q_r, q_y)


class H2Simulator:
    """Thread-safe closed-loop Unitree H2 physics/RPC simulator."""

    def __init__(self):
        self._lock = Lock()
        self._t0 = time.monotonic()
        self._last_step = self._t0

        # Controller / FSM state
        self.fsm_id: int = 4  # Start in Locked Stand
        self.balance_mode: int = 0
        self.speed_mode: int = 1
        self.swing_height: float = 0.08
        self.stand_height: float = 0.0
        self.arm_sdk_enabled: bool = False
        self.motion_mode_name: str = "ai"
        self.motion_mode_form: str = "0"

        # Velocity & odometry
        self.cmd_vx: float = 0.0
        self.cmd_vy: float = 0.0
        self.cmd_omega: float = 0.0
        self.vel_expire_t: float = 0.0
        self.vx: float = 0.0
        self.vy: float = 0.0
        self.omega: float = 0.0
        self.x: float = 0.0
        self.y: float = 0.0
        self.z: float = 1.04
        self.yaw: float = 0.0

        # Upper-body gestures / punch / dance
        self.active_arm_action: int = 99
        self.arm_action_until: float = 0.0
        self.active_dance: str | None = None
        self.dance_until: float = 0.0
        self.punch_until: float = 0.0
        self.punch_params: list[float] = []

        # 31 motors thermal + kinematic state
        self.q = [0.0] * NUM_MOTORS
        self.dq = [0.0] * NUM_MOTORS
        self.tau = [0.0] * NUM_MOTORS
        self.surface_temps = [32.0 + 0.25 * (i % 6) for i in range(NUM_MOTORS)]
        self.winding_temps = [35.0 + 0.3 * (i % 6) for i in range(NUM_MOTORS)]
        self.motor_faults = [0] * NUM_MOTORS

        # BMS & VUI & Services
        self.soc: float = 84.0
        self.cell_imbalance_mv: int = 12
        self.volume: int = 70
        self.led_rgb: list[int] = [56, 189, 248]
        self.last_tts: dict[str, Any] | None = None
        self.asr_log: list[dict[str, Any]] = []
        self.services: dict[str, dict[str, Any]] = {
            s["name"]: {"name": s["name"], "status": 0, "protect": bool(s["protected"])}
            for s in KNOWN_SERVICES
        }

        # BrainCo hands
        self.hands: dict[str, dict[str, Any]] = {
            "left": {"positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.08] * 6, "target": [0.0] * 6},
            "right": {"positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.08] * 6, "target": [0.0] * 6},
        }

        # Fault injection flags
        self.fault_api_timeout: bool = False
        self.fault_overheat_motor: int | None = None

    # ------------------------------------------------------------------ Fault Injection
    def inject_fault(self, kind: str, **kwargs: Any) -> dict[str, Any]:
        with self._lock:
            if kind == "overheat":
                mid = int(kwargs.get("motor_id", 3))
                temp = float(kwargs.get("temp", 80.0))
                if 0 <= mid < NUM_MOTORS:
                    self.fault_overheat_motor = mid
                    self.winding_temps[mid] = temp
                    self.surface_temps[mid] = max(self.surface_temps[mid], temp - 5.0)
                    return {"ok": True, "message": f"Injected overheat ({temp:.0f} C) on motor #{mid}"}
            elif kind == "motor_fault":
                mid = int(kwargs.get("motor_id", 9))
                mask = int(kwargs.get("mask", 0x00000010))
                if 0 <= mid < NUM_MOTORS:
                    self.motor_faults[mid] = mask
                    return {"ok": True, "message": f"Injected fault 0x{mask:08X} on motor #{mid}"}
            elif kind == "low_battery":
                self.soc = float(kwargs.get("soc", 18.0))
                return {"ok": True, "message": f"Battery SoC set to {self.soc:.0f}%"}
            elif kind == "critical_battery":
                self.soc = float(kwargs.get("soc", 8.0))
                return {"ok": True, "message": f"Battery SoC set to {self.soc:.0f}%"}
            elif kind == "cell_imbalance":
                self.cell_imbalance_mv = int(kwargs.get("delta_mv", 120))
                return {"ok": True, "message": f"BMS cell delta set to {self.cell_imbalance_mv} mV"}
            elif kind == "api_timeout":
                self.fault_api_timeout = bool(kwargs.get("enabled", True))
                return {"ok": True, "message": f"API timeout fault {'enabled' if self.fault_api_timeout else 'disabled'}"}
            elif kind == "external_fsm":
                fid = int(kwargs.get("fsm_id", 1))
                self.fsm_id = fid
                self.cmd_vx = self.cmd_vy = self.cmd_omega = 0.0
                return {"ok": True, "message": f"Simulated external RC switch to FSM {fid}"}
            elif kind == "clear":
                self.fault_overheat_motor = None
                self.fault_api_timeout = False
                self.motor_faults = [0] * NUM_MOTORS
                self.surface_temps = [33.0] * NUM_MOTORS
                self.winding_temps = [36.0] * NUM_MOTORS
                self.soc = 84.0
                self.cell_imbalance_mv = 12
                return {"ok": True, "message": "Cleared all simulated faults"}
        return {"ok": False, "error": f"Unknown fault kind: {kind}"}

    # ------------------------------------------------------------------ RPC Handling
    def handle_api_request(self, service: str, api_id: int, parameter: str) -> tuple[int, str]:
        """Execute a Unitree RPC request and return (status_code, json_payload)."""
        try:
            params = json.loads(parameter) if parameter else {}
        except Exception:
            return 3204, json.dumps({"error": "Malformed JSON parameter"})

        now = time.monotonic()
        with self._lock:
            if service == "sport":
                return self._handle_sport(api_id, params, now)
            if service == "arm":
                return self._handle_arm(api_id, params, now)
            if service == "voice":
                return self._handle_voice(api_id, params, now)
            if service == "motion_switcher":
                return self._handle_motion_switcher(api_id, params)
            if service == "robot_state":
                return self._handle_robot_state(api_id, params)
            return 3203, json.dumps({"error": f"Unknown service {service}"})

    def _handle_sport(self, api_id: int, params: dict[str, Any], now: float) -> tuple[int, str]:
        if self.services["ai_sport"]["status"] != 0 and api_id in (
            SPORT_API_SET_FSM_ID, SPORT_API_SET_VELOCITY, SPORT_API_SET_BALANCE_MODE
        ):
            return 7301, json.dumps({"error": "ai_sport service stopped"})

        if api_id == SPORT_API_GET_FSM_ID:
            return 0, json.dumps({"data": self.fsm_id})
        if api_id == SPORT_API_GET_FSM_MODE:
            moving = 1 if (abs(self.vx) > 0.02 or abs(self.vy) > 0.02 or abs(self.omega) > 0.02) else 0
            return 0, json.dumps({"data": moving})
        if api_id == SPORT_API_GET_BALANCE_MODE:
            return 0, json.dumps({"data": self.balance_mode})
        if api_id == SPORT_API_GET_SWING_HEIGHT:
            return 0, json.dumps({"data": self.swing_height})
        if api_id == SPORT_API_GET_STAND_HEIGHT:
            return 0, json.dumps({"data": self.stand_height})
        if api_id == SPORT_API_GET_PHASE:
            return 0, json.dumps({"data": [0.0, 0.0]})
        if api_id == SPORT_API_GET_ARM_SDK_STATUS:
            return 0, json.dumps({"data": self.arm_sdk_enabled})
        if api_id == SPORT_API_GET_AVAILABLE_FSM_IDS:
            ids = sorted(H2_FSM_MODES.keys())
            names = [H2_FSM_MODES[i]["name"] for i in ids]
            return 0, json.dumps({"ids": ids, "names": names})

        if api_id == SPORT_API_SET_FSM_ID:
            fid = params.get("data")
            if not isinstance(fid, int) or fid not in H2_FSM_MODES:
                return 7302, json.dumps({"error": f"Invalid H2 FSM ID: {fid}"})
            self.fsm_id = fid
            if fid not in (601, 701, 703):
                self.cmd_vx = self.cmd_vy = self.cmd_omega = 0.0
                self.active_dance = None
            return 0, json.dumps({"data": self.fsm_id})

        if api_id == SPORT_API_SET_BALANCE_MODE:
            bm = params.get("data")
            if bm not in (0, 1):
                return 3204, json.dumps({"error": f"Invalid balance mode: {bm}"})
            self.balance_mode = int(bm)
            return 0, json.dumps({"data": self.balance_mode})

        if api_id == SPORT_API_SET_SWING_HEIGHT:
            self.swing_height = float(params.get("data", 0.08))
            return 0, json.dumps({"data": self.swing_height})

        if api_id == SPORT_API_SET_STAND_HEIGHT:
            self.stand_height = float(params.get("data", 0.0))
            return 0, json.dumps({"data": self.stand_height})

        if api_id == SPORT_API_SET_VELOCITY:
            vel = params.get("velocity")
            dur = float(params.get("duration", 1.0))
            if not isinstance(vel, list) or len(vel) != 3:
                return 3204, json.dumps({"error": "velocity must be [vx, vy, omega]"})
            vx, vy, om = float(vel[0]), float(vel[1]), float(vel[2])
            if abs(vx) < 1e-4 and abs(vy) < 1e-4 and abs(om) < 1e-4:
                self.cmd_vx = self.cmd_vy = self.cmd_omega = 0.0
                self.vel_expire_t = now
                return 0, json.dumps({"data": [0.0, 0.0, 0.0]})
            if self.fsm_id not in (601, 701, 703):
                return 7301, json.dumps({"error": f"Velocity rejected in FSM {self.fsm_id}"})
            self.cmd_vx, self.cmd_vy, self.cmd_omega = vx, vy, om
            self.vel_expire_t = now + max(0.05, dur)
            return 0, json.dumps({"velocity": [vx, vy, om], "duration": dur})

        if api_id == SPORT_API_SET_ARM_TASK:
            tid = int(params.get("data", -1))
            if tid not in (0, 1, 2, 3):
                return 7303, json.dumps({"error": f"Invalid sport arm task {tid}"})
            self.active_arm_action = 26 if tid in (0, 1) else 27
            self.arm_action_until = now + 2.5
            return 0, json.dumps({"data": tid})

        if api_id == SPORT_API_SET_SPEED_MODE:
            sm = int(params.get("data", 1))
            self.speed_mode = sm
            return 0, json.dumps({"data": sm})

        if api_id == SPORT_API_SET_PUNCH_API:
            vec = params.get("data")
            if not isinstance(vec, list) or not vec:
                return 3204, json.dumps({"error": "punch requires float list"})
            self.punch_params = [float(x) for x in vec]
            self.punch_until = now + 1.8
            return 0, json.dumps({"data": self.punch_params})

        if api_id == SPORT_API_SET_ARM_SDK_STATUS:
            self.arm_sdk_enabled = bool(params.get("data", False))
            return 0, json.dumps({"data": self.arm_sdk_enabled})

        return 3203, json.dumps({"error": f"Unsupported sport API ID {api_id}"})

    def _handle_arm(self, api_id: int, params: dict[str, Any], now: float) -> tuple[int, str]:
        if api_id == 7107:  # GetActionList
            actions = [{"id": k, "name": v["name"]} for k, v in ARM_ACTIONS.items()]
            return 0, json.dumps({"actions": actions})
        if api_id == 7106:  # ExecuteAction
            aid = params.get("data")
            if not isinstance(aid, int) or aid not in ARM_ACTIONS:
                return 7303, json.dumps({"error": f"Unknown arm action ID: {aid}"})
            self.active_arm_action = aid
            self.arm_action_until = 0.0 if aid == 99 else (now + 3.5)
            return 0, json.dumps({"data": aid, "name": ARM_ACTIONS[aid]["name"]})
        return 3203, json.dumps({"error": f"Unsupported arm API ID {api_id}"})

    def _handle_voice(self, api_id: int, params: dict[str, Any], now: float) -> tuple[int, str]:
        if api_id == 1001:  # TTS
            text = str(params.get("text", "")).strip()
            if not text:
                return 3204, json.dumps({"error": "Empty TTS text"})
            self.last_tts = {"text": text, "speaker_id": int(params.get("speaker_id", 1)), "t": time.time()}
            self.asr_log.append({
                "index": len(self.asr_log) + 1,
                "timestamp": int(time.time() * 1000),
                "text": f"[Sim TTS Spk {self.last_tts['speaker_id']}] {text}",
                "angle": 90,
                "speaker_id": self.last_tts["speaker_id"],
                "sense": "neutral",
                "confidence": 1.0,
                "language": "zh-CN" if self.last_tts["speaker_id"] == 0 else "en-US",
                "is_final": True,
            })
            self.asr_log = self.asr_log[-20:]
            return 0, json.dumps({"played": True})
        if api_id == 1004:
            return 0, json.dumps({"stopped": True})
        if api_id == 1005:
            return 0, json.dumps({"volume": self.volume})
        if api_id == 1006:
            vol = int(params.get("volume", 70))
            if not (0 <= vol <= 100):
                return 3204, json.dumps({"error": "volume out of range 0..100"})
            self.volume = vol
            return 0, json.dumps({"volume": self.volume})
        if api_id == 1010:
            self.led_rgb = [
                max(0, min(255, int(params.get("R", 0)))),
                max(0, min(255, int(params.get("G", 0)))),
                max(0, min(255, int(params.get("B", 0)))),
            ]
            return 0, json.dumps({"rgb": self.led_rgb})
        return 3203, json.dumps({"error": f"Unsupported voice API ID {api_id}"})

    def _handle_motion_switcher(self, api_id: int, params: dict[str, Any]) -> tuple[int, str]:
        if api_id == 1001:  # CheckMode
            return 0, json.dumps({"name": self.motion_mode_name, "form": self.motion_mode_form})
        if api_id == 1002:  # SelectMode
            name = str(params.get("name", "")).strip()
            if name not in ("ai", "normal", "regular", "advanced"):
                return 7004, json.dumps({"error": f"Unsupported mode {name}"})
            self.motion_mode_name = name
            return 0, json.dumps({"name": name})
        if api_id == 1003:  # ReleaseMode
            self.motion_mode_name = ""
            self.fsm_id = 1
            self.cmd_vx = self.cmd_vy = self.cmd_omega = 0.0
            return 0, json.dumps({"released": True})
        return 3203, json.dumps({"error": f"Unsupported motion_switcher API ID {api_id}"})

    def _handle_robot_state(self, api_id: int, params: dict[str, Any]) -> tuple[int, str]:
        if api_id == 1003:  # ServiceList
            return 0, json.dumps(list(self.services.values()))
        if api_id == 1001:  # ServiceSwitch
            name = str(params.get("name", ""))
            sw = int(params.get("switch", 1))
            if name not in self.services:
                return 5201, json.dumps({"error": f"Unknown service {name}"})
            if self.services[name]["protect"]:
                return 5202, json.dumps({"status": 5, "error": "Service is protected"})
            # RobotStateClient expects status 0 = on, 1 = off
            self.services[name]["status"] = 0 if sw == 1 else 1
            return 0, json.dumps({"status": self.services[name]["status"]})
        if api_id == 1006:  # GetPkgVersion
            return 0, json.dumps({
                "packageVersion": "2.5.4.88-sim",
                "moduleVersionMap": {"ai_sport": "2.5.4.88", "vui_service": "2.3.0.1", "state_estimator": "2.1.0.12"},
            })
        return 0, json.dumps({})

    def trigger_rc_command(self, cmd_id: str) -> None:
        now = time.monotonic()
        with self._lock:
            if cmd_id in ("damping", "damping_protect", "dance_estop"):
                self.fsm_id = 1
                self.active_dance = None
                self.motion_mode_name = "ai"
                self.cmd_vx = self.cmd_vy = self.cmd_omega = 0.0
            elif cmd_id == "zero_moment":
                self.fsm_id = 0
                self.active_dance = None
                self.motion_mode_name = "ai"
                self.cmd_vx = self.cmd_vy = self.cmd_omega = 0.0
            elif cmd_id == "locked_standing":
                self.fsm_id = 4
            elif cmd_id == "lie_stand":
                self.fsm_id = 4 if self.fsm_id == 803 else 803
            elif cmd_id == "regular_mode":
                self.fsm_id = 601
                self.speed_mode = 1
                self.motion_mode_name = "ai"
            elif cmd_id == "running_mode":
                self.fsm_id = 601
                self.speed_mode = 2
                self.motion_mode_name = "running"
            elif cmd_id == "dance_mode":
                self.fsm_id = 701
                self.arm_sdk_enabled = True
                self.motion_mode_name = "dance"
            elif cmd_id == "kungfu_mode":
                self.fsm_id = 701
                self.arm_sdk_enabled = True
                self.motion_mode_name = "kungfu"
            elif cmd_id == "boxing_mode":
                self.fsm_id = 701
                self.arm_sdk_enabled = True
                self.motion_mode_name = "boxing"
            elif cmd_id == "ballet_mode":
                self.fsm_id = 701
                self.arm_sdk_enabled = True
                self.motion_mode_name = "ballet"
            elif cmd_id in ("dance_1", "dance_2", "dance_3", "dance_4"):
                self.active_dance = cmd_id
                self.dance_until = now + 4.5
            elif cmd_id in ("kungfu_1", "kungfu_2", "kungfu_3", "kungfu_4"):
                self.active_dance = cmd_id
                self.dance_until = now + 4.0
            elif cmd_id == "release":
                self.active_arm_action = 99
                self.arm_action_until = 0.0
                self.active_dance = None

    def send_hand_positions(self, side: str, positions: list[float], speed: float) -> None:
        with self._lock:
            for s in (["left", "right"] if side == "both" else [side]):
                if s in self.hands:
                    self.hands[s]["target"] = [round(float(p), 3) for p in positions[:6]]
                    self.hands[s]["positions"] = [round(float(p), 3) for p in positions[:6]]
                    self.hands[s]["speeds"] = [round(float(speed), 2)] * 6
                    self.hands[s]["currents"] = [round(0.08 + 0.14 * float(p), 3) for p in positions[:6]]

    # ------------------------------------------------------------------ Physics & Telemetry Step
    def step(self, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        with self._lock:
            dt = max(0.001, min(0.25, now - self._last_step))
            self._last_step = now
            t = now - self._t0

            if now > self.vel_expire_t or self.fsm_id not in (601, 701, 703):
                self.cmd_vx = self.cmd_vy = self.cmd_omega = 0.0

            alpha = min(1.0, dt * 6.0)
            self.vx += (self.cmd_vx - self.vx) * alpha
            self.vy += (self.cmd_vy - self.vy) * alpha
            self.omega += (self.cmd_omega - self.omega) * alpha

            # Integrate 2D pose
            cy, sy = math.cos(self.yaw), math.sin(self.yaw)
            self.x += (self.vx * cy - self.vy * sy) * dt
            self.y += (self.vx * sy + self.vy * cy) * dt
            self.yaw = (self.yaw + self.omega * dt + math.pi) % (2 * math.pi) - math.pi

            speed = math.hypot(self.vx, self.vy)
            target_q = [0.0] * NUM_MOTORS

            # Base posture targets by FSM (compensating H2's ±30 deg canted hip frames)
            if self.fsm_id in (2, 3):  # Squat / Sit
                hip_theta, knee_p, ank_p = (-0.75, 1.45, -0.70) if self.fsm_id == 2 else (-1.15, 1.95, -0.75)
                lp, lr, ly = _canted_hip_ik(hip_theta, -1)
                rp, rr, ry = _canted_hip_ik(hip_theta, +1)
                target_q[0], target_q[1], target_q[2] = lp, lr, ly
                target_q[6], target_q[7], target_q[8] = rp, rr, ry
                target_q[3] = target_q[9] = min(2.45, max(0.0, knee_p))
                target_q[5] = target_q[11] = max(-1.13, min(0.61, ank_p))
                self.z = 0.78 if self.fsm_id == 2 else 0.60
            elif self.fsm_id == 803:  # Lie down
                target_q[14] = 0.35
                lp, lr, ly = _canted_hip_ik(-0.35, -1)
                rp, rr, ry = _canted_hip_ik(-0.35, +1)
                target_q[0], target_q[1], target_q[2] = lp, lr, ly
                target_q[6], target_q[7], target_q[8] = rp, rr, ry
                self.z = 0.25
            elif self.fsm_id in (601, 701, 703):
                # Locomotion (still in Balance Stand when vx/vy/omega == 0, arms straight down in walk)
                is_moving = speed > 0.02 or abs(self.omega) > 0.05
                is_stepping = is_moving or (self.balance_mode == 1)
                is_running = (self.motion_mode_name == "running") or (speed > 0.95)
                if not is_stepping:
                    lp, lr, ly = _canted_hip_ik(-0.10, -1)
                    rp, rr, ry = _canted_hip_ik(-0.10, +1)
                    target_q[0], target_q[1], target_q[2] = lp, lr, ly
                    target_q[6], target_q[7], target_q[8] = rp, rr, ry
                    target_q[3] = target_q[9] = 0.20
                    target_q[5] = target_q[11] = -0.10
                    target_q[15] = target_q[22] = 0.0
                    target_q[18] = target_q[25] = 0.06
                    self.z = 1.04
                elif is_running and is_moving:
                    amp = min(0.75, 0.28 + 0.24 * speed)
                    freq = min(8.5, 5.2 + 1.4 * speed)
                    ph = t * freq
                    theta_l = -0.22 + amp * math.sin(ph)
                    theta_r = -0.22 + amp * math.sin(ph + math.pi)
                    lp, lr, ly = _canted_hip_ik(theta_l, -1)
                    rp, rr, ry = _canted_hip_ik(theta_r, +1)
                    target_q[0], target_q[1], target_q[2] = lp, lr, ly
                    target_q[6], target_q[7], target_q[8] = rp, rr, ry
                    target_q[3] = min(2.45, max(0.0, 0.42 + max(0.0, -amp * 1.25 * math.sin(ph))))
                    target_q[5] = max(-1.13, min(0.61, -0.22 - 0.55 * amp * math.sin(ph)))
                    target_q[9] = min(2.45, max(0.0, 0.42 + max(0.0, -amp * 1.25 * math.sin(ph + math.pi))))
                    target_q[11] = max(-1.13, min(0.61, -0.22 - 0.55 * amp * math.sin(ph + math.pi)))
                    target_q[14] = 0.12
                    target_q[15] = 0.45 * math.sin(ph + math.pi)
                    target_q[22] = 0.45 * math.sin(ph)
                    target_q[18] = target_q[25] = 0.85
                    self.z = 1.00 + 0.03 * abs(math.sin(ph))
                else:
                    amp = min(0.48, 0.14 + 0.35 * max(speed, abs(self.omega) * 0.4))
                    freq = 3.8 + 1.2 * min(speed, 1.0)
                    ph = t * freq
                    theta_l = -0.14 + amp * math.sin(ph)
                    theta_r = -0.14 + amp * math.sin(ph + math.pi)
                    lp, lr, ly = _canted_hip_ik(theta_l, -1)
                    rp, rr, ry = _canted_hip_ik(theta_r, +1)
                    target_q[0], target_q[1], target_q[2] = lp, lr, ly
                    target_q[6], target_q[7], target_q[8] = rp, rr, ry
                    target_q[3] = min(2.45, max(0.0, 0.28 + max(0.0, -amp * 1.1 * math.sin(ph))))
                    target_q[5] = max(-1.13, min(0.61, -0.14 - 0.5 * amp * math.sin(ph)))
                    target_q[9] = min(2.45, max(0.0, 0.28 + max(0.0, -amp * 1.1 * math.sin(ph + math.pi))))
                    target_q[11] = max(-1.13, min(0.61, -0.14 - 0.5 * amp * math.sin(ph + math.pi)))
                    # Real H2 keeps arms straight down during Walk mode
                    target_q[15] = target_q[22] = 0.0
                    target_q[18] = target_q[25] = 0.06
                    self.z = 1.02 + 0.012 * abs(math.sin(ph))
            else:
                # Stand / Damp / ZeroTorque
                lp, lr, ly = _canted_hip_ik(-0.10, -1)
                rp, rr, ry = _canted_hip_ik(-0.10, +1)
                target_q[0], target_q[1], target_q[2] = lp, lr, ly
                target_q[6], target_q[7], target_q[8] = rp, rr, ry
                target_q[3] = target_q[9] = 0.20
                target_q[5] = target_q[11] = -0.10
                target_q[15] = target_q[22] = 0.0
                target_q[18] = target_q[25] = 0.06
                self.z = 1.04

            # Upper-body Arm Action overlays
            if now < self.arm_action_until and self.active_arm_action != 99:
                aid = self.active_arm_action
                if aid in (25, 26):  # Wave
                    target_q[22] = -1.6
                    target_q[23] = -0.7
                    target_q[25] = 1.1 + 0.35 * math.sin(t * 6.0)
                elif aid == 27:  # Shake hand
                    target_q[22] = -0.95
                    target_q[25] = 0.65
                elif aid in (15, 23):  # Hands up / right raise
                    target_q[22] = -2.2
                    if aid == 15:
                        target_q[15] = -2.2
                elif aid == 17:  # Clap
                    target_q[15] = target_q[22] = -0.75
                    target_q[16] = 0.25 + 0.15 * math.sin(t * 8.0)
                    target_q[23] = -0.25 - 0.15 * math.sin(t * 8.0)
                else:
                    target_q[15] = target_q[22] = -0.85
                    target_q[18] = target_q[25] = 0.9

            if now < self.punch_until:
                target_q[22] = -1.45
                target_q[25] = 0.15
                target_q[12] = -0.35

            if self.motion_mode_name == "kungfu" and self.fsm_id >= 600:
                target_q[12] = -0.25
                target_q[15] = -0.85
                target_q[16] = 0.25
                target_q[18] = 1.25
                target_q[22] = -1.15
                target_q[23] = -0.20
                target_q[25] = 1.05
            elif self.motion_mode_name == "boxing" and self.fsm_id >= 600:
                target_q[15] = target_q[22] = -1.05
                target_q[18] = target_q[25] = 1.65 + 0.12 * math.sin(t * 5.0)
                target_q[12] = 0.18 * math.sin(t * 3.0)
            elif self.motion_mode_name == "ballet" and self.fsm_id >= 600:
                target_q[15] = target_q[22] = -1.55
                target_q[16] = 0.65
                target_q[23] = -0.65
                target_q[18] = target_q[25] = 0.45

            if self.active_dance and now < self.dance_until:
                if self.active_dance == "kungfu_1":  # Palm Strike
                    target_q[12] = -0.55
                    target_q[22] = -1.45
                    target_q[25] = 0.12
                    target_q[15] = -0.75
                    target_q[18] = 1.40
                elif self.active_dance == "kungfu_2":  # High Kick
                    lp, lr, ly = _canted_hip_ik(-1.35, -1)
                    target_q[0], target_q[1], target_q[2] = lp, lr, ly
                    target_q[3] = 0.35
                    target_q[15] = -1.15
                    target_q[18] = 1.35
                    target_q[22] = -1.15
                    target_q[25] = 1.35
                elif self.active_dance == "kungfu_3":  # Horse Stance
                    lp, lr, ly = _canted_hip_ik(-0.65, -1)
                    rp, rr, ry = _canted_hip_ik(-0.65, +1)
                    target_q[0], target_q[1], target_q[2] = lp, lr + 0.25, ly
                    target_q[6], target_q[7], target_q[8] = rp, rr - 0.25, ry
                    target_q[3] = target_q[9] = 1.25
                    target_q[5] = target_q[11] = -0.55
                    target_q[15] = target_q[22] = -0.95
                    target_q[18] = target_q[25] = 1.45
                elif self.active_dance == "kungfu_4":  # Spin Combo
                    target_q[12] = 0.65 * math.sin(t * 5.0)
                    target_q[15] = -1.2 + 0.6 * math.sin(t * 6.0)
                    target_q[22] = -1.2 + 0.6 * math.cos(t * 6.0)
                    target_q[18] = 0.6 + 0.5 * math.sin(t * 6.0)
                    target_q[25] = 0.6 + 0.5 * math.cos(t * 6.0)
                elif self.active_dance == "dance_2":
                    target_q[12] = 0.35 * math.sin(t * 4.5)
                    target_q[16] = 0.45 + 0.35 * math.sin(t * 4.5)
                    target_q[23] = -0.45 - 0.35 * math.sin(t * 4.5)
                    target_q[15] = target_q[22] = -1.1
                elif self.active_dance == "dance_3":
                    target_q[12] = 0.45 * math.cos(t * 4.0)
                    target_q[15] = -1.35 + 0.45 * math.sin(t * 6.0)
                    target_q[22] = -0.55 + 0.45 * math.sin(t * 6.0)
                    target_q[3] = 0.35 + 0.25 * max(0.0, math.sin(t * 4.0))
                    target_q[9] = 0.35 + 0.25 * max(0.0, -math.sin(t * 4.0))
                else:  # dance_1 / dance_4
                    target_q[12] = 0.4 * math.sin(t * 4.0)
                    target_q[15] = -0.9 + 0.5 * math.sin(t * 5.0)
                    target_q[22] = -0.9 + 0.5 * math.cos(t * 5.0)
            elif self.active_dance and now >= self.dance_until:
                self.active_dance = None

            # Smooth joint integration & coupled thermal model
            motors = []
            positions = []
            q_blend = min(1.0, dt * 8.0)
            for i in range(NUM_MOTORS):
                prev_q = self.q[i]
                self.q[i] = prev_q + (target_q[i] - prev_q) * q_blend
                self.dq[i] = (self.q[i] - prev_q) / dt
                effort = abs(self.dq[i]) * 2.5 + (4.5 if i in (0, 3, 6, 9, 12) and self.fsm_id >= 2 else 0.4)
                self.tau[i] = round(effort * math.copysign(1.0, self.dq[i] + 1e-4), 3)

                if self.fault_overheat_motor != i:
                    ambient = 31.0
                    heat_in = 0.04 * effort + (0.45 if i in (3, 9) and speed > 0.05 else 0.0)
                    self.winding_temps[i] += (ambient + heat_in * 14.0 - self.winding_temps[i]) * dt * 0.05
                    self.surface_temps[i] += (self.winding_temps[i] - 3.0 - self.surface_temps[i]) * dt * 0.04

                t_surf = int(round(self.surface_temps[i]))
                t_wind = int(round(self.winding_temps[i]))
                m_fault = self.motor_faults[i]
                motors.append({
                    "motor_id": i,
                    "motor_name": MOTOR_NAMES.get(i, f"Motor {i}"),
                    "mesh_name": MOTOR_TO_MESH.get(i, ""),
                    "surface": t_surf,
                    "winding": t_wind,
                    "temp1": t_surf,
                    "temp2": t_wind,
                    "avg": round((t_surf + t_wind) / 2.0, 1),
                    "position": round(self.q[i], 5),
                    "velocity": round(self.dq[i], 4),
                    "torque": self.tau[i],
                    "voltage": 65.2,
                    "mode": 0 if self.fsm_id == 0 else 1,
                    "motorstate": m_fault,
                    "motorstate_hex": f"0x{m_fault:08X}" if m_fault else "0x0",
                })
                positions.append({
                    "motor_id": i,
                    "position": round(self.q[i], 5),
                    "link_name": MOTOR_TO_MESH.get(i, None),
                })

            # BMS load coupling
            current_a = -(1.8 + 4.5 * speed + (1.2 if self.fsm_id >= 2 else 0.0))
            self.soc = max(0.0, self.soc - abs(current_a) * dt * 0.002)
            base_mv = int(3150 + 850 * (self.soc / 100.0))
            cells = [base_mv + int(4 * math.sin(t * 0.2 + k)) for k in range(18)]
            if self.cell_imbalance_mv > 0:
                cells[0] = max(2700, cells[0] - self.cell_imbalance_mv)
            pack_v = round(sum(cells) / 1000.0, 2)

            roll = 0.02 * math.sin(t) if self.fsm_id != 803 else 0.05
            pitch = 0.015 * math.cos(t) if self.fsm_id != 803 else 1.35

            return {
                "temperatures": motors,
                "positions": positions,
                "timestamp": time.time(),
                "imu_pelvis": {
                    "rpy": [round(roll, 4), round(pitch, 4), round(self.yaw, 4)],
                    "rpy_deg": [round(math.degrees(roll), 1), round(math.degrees(pitch), 1), round(math.degrees(self.yaw), 1)],
                    "quaternion": [1.0, 0.0, 0.0, 0.0],
                    "gyroscope": [0.0, 0.0, round(self.omega, 3)],
                    "accelerometer": [0.0, 0.0, 9.81],
                    "temperature": 42,
                },
                "imu_torso": {
                    "rpy": [round(roll * 0.8, 4), round(pitch * 0.9, 4), round(self.yaw, 4)],
                    "rpy_deg": [round(math.degrees(roll * 0.8), 1), round(math.degrees(pitch * 0.9), 1), round(math.degrees(self.yaw), 1)],
                    "quaternion": [1.0, 0.0, 0.0, 0.0],
                    "gyroscope": [0.0, 0.0, round(self.omega, 3)],
                    "accelerometer": [0.0, 0.0, 9.81],
                    "temperature": 44,
                },
                "bms": {
                    "soc": int(round(self.soc)),
                    "soh": 100,
                    "voltage_v": pack_v,
                    "bms_voltages_v": [pack_v],
                    "current_a": round(current_a, 2),
                    "current_ma": int(current_a * 1000),
                    "power_w": round(pack_v * current_a, 1),
                    "cycle": 14,
                    "temperatures": [34, 32, 33, 33, 35],
                    "temp_max": 35,
                    "cell_count": 18,
                    "cell_min_mv": min(cells),
                    "cell_max_mv": max(cells),
                    "cell_delta_mv": max(cells) - min(cells),
                    "cells_mv": cells,
                    "bmsstate": [577, 0, 0, 0, 18],
                    "timestamp": time.time(),
                },
                "mainboard": {
                    "temperatures": [50, 54, 57, 36],
                    "temp_max": 57,
                    "fan_state": [1, 1, 0, 0, 0, 0],
                    "state": [265, 0, 0, 0, 0, 0],
                    "timestamp": time.time(),
                },
                "odom": {
                    "x": round(self.x, 3),
                    "y": round(self.y, 3),
                    "z": round(self.z, 3),
                    "yaw": round(self.yaw, 3),
                    "vx": round(self.vx, 3),
                    "vy": round(self.vy, 3),
                    "omega": round(self.omega, 3),
                },
                "motion_mode": {
                    "name": self.motion_mode_name or "Developer / Released",
                    "form": self.motion_mode_form,
                    "fsm_id": self.fsm_id,
                    "fsm_name": H2_FSM_MODES.get(self.fsm_id, {}).get("name", f"FSM {self.fsm_id}"),
                    "balance_mode": self.balance_mode,
                    "speed_mode": self.speed_mode,
                    "arm_sdk": self.arm_sdk_enabled,
                    "source": "simulator",
                },
                "vui": {
                    "volume": self.volume,
                    "led_rgb": list(self.led_rgb),
                    "last_tts": self.last_tts,
                    "asr_log": list(self.asr_log),
                },
                "services": list(self.services.values()),
                "hands": {
                    "service_running": True,
                    "service_binary_exists": True,
                    "serial_ports": ["/dev/ttyHAND_L (sim)", "/dev/ttyHAND_R (sim)"],
                    "finger_names": BRAINCO_FINGER_NAMES,
                    "left": {**self.hands["left"], "connected": True, "age": 0.01},
                    "right": {**self.hands["right"], "connected": True, "age": 0.01},
                },
                "arm_action": {
                    "id": self.active_arm_action,
                    "name": ARM_ACTIONS.get(self.active_arm_action, {}).get("name", "release arm"),
                    "holding": self.active_arm_action != 99 and now < self.arm_action_until,
                },
            }
