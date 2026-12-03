"""Server-side humanoid safety interlocks, request ID tracking, and alerts.

Follows A2-W safety patterns (ADR-018, REQ-030..036) adapted for bipedal H2
safety (ISO 10218:2025 & ISO/CD 25785-1 compliant damping vs zero-torque).
All classes in this module are pure Python (no ROS 2 / SDK2 runtime required).
"""
from __future__ import annotations

import collections
import math
import time
from dataclasses import dataclass, field
from threading import Lock
from typing import Any

from .api_catalog import (
    DEFAULT_LOCOMOTION_FSMS,
    H2_FSM_MODES,
    RC_COMMANDS,
    decode_error_code,
)


@dataclass
class SafetyConfig:
    """Tunable safety limits and thresholds for Unitree H2 console."""

    max_vx: float = 0.8
    max_vy: float = 0.4
    max_omega: float = 0.8
    teleop_timeout: float = 0.4
    stop_retry_period: float = 0.3
    max_stop_attempts: int = 3
    reply_timeout: float = 2.5
    external_fsm_blanking: float = 3.0
    external_fsm_confirm_samples: int = 2
    moving_linear_thresh: float = 0.05
    moving_yaw_thresh: float = 0.15
    motor_warn_temp: float = 55.0
    motor_hot_temp: float = 75.0
    motor_temp_hyst: float = 3.0
    batt_warn_pct: float = 20.0
    batt_crit_pct: float = 10.0
    batt_hyst_pct: float = 2.0
    cell_delta_warn_mv: int = 80
    joystick_deadzone: float = 0.12
    joystick_expo: float = 1.4


def shape_joystick(x: float, deadzone: float = 0.12, expo: float = 1.4) -> float:
    """Apply dead zone and expo curve to a normalized stick deflection [-1, 1]."""
    if not isinstance(x, (int, float)) or isinstance(x, bool) or not math.isfinite(x):
        return 0.0
    ax = abs(float(x))
    if ax <= deadzone:
        return 0.0
    scaled = min(1.0, (ax - deadzone) / max(1e-6, 1.0 - deadzone))
    mag = scaled ** expo
    return math.copysign(round(mag, 4), x)


class EventLog:
    """Thread-safe bounded ring buffer of human-readable operator & RPC events."""

    def __init__(self, maxlen: int = 300):
        self._lock = Lock()
        self._seq = 0
        self._items: collections.deque[dict[str, Any]] = collections.deque(maxlen=maxlen)

    def add(self, text: str, level: str = "info", source: str = "system", extra: dict[str, Any] | None = None) -> dict[str, Any]:
        lvl = level if level in ("info", "warn", "error", "rpc") else "info"
        with self._lock:
            self._seq += 1
            entry: dict[str, Any] = {
                "id": self._seq,
                "t": round(time.time(), 3),
                "level": lvl,
                "source": source,
                "text": str(text),
            }
            if extra:
                entry["extra"] = extra
            self._items.append(entry)
            return entry

    def recent(self, limit: int = 100) -> list[dict[str, Any]]:
        with self._lock:
            items = list(self._items)
        return items[-max(1, int(limit)):]


class RequestTracker:
    """Tracks every unitree_api request with strictly increasing IDs, RTT, and timeouts."""

    def __init__(self, reply_timeout: float = 2.5, history_len: int = 60):
        self._lock = Lock()
        self._last_id = 0
        self._reply_timeout = float(reply_timeout)
        self._pending: dict[tuple[str, int], dict[str, Any]] = {}
        self._history: collections.deque[dict[str, Any]] = collections.deque(maxlen=history_len)

    def next_id(self) -> int:
        with self._lock:
            rid = time.monotonic_ns() // 1000
            if rid <= self._last_id:
                rid = self._last_id + 1
            self._last_id = rid
            return rid

    def register(
        self,
        service: str,
        api_id: int,
        label: str,
        req_id: int | None = None,
        meta: dict[str, Any] | None = None,
        now: float | None = None,
    ) -> int:
        now = time.monotonic() if now is None else now
        if req_id is None:
            req_id = self.next_id()
        rec = {
            "id": int(req_id),
            "service": str(service),
            "api_id": int(api_id),
            "label": str(label),
            "sent_mono": float(now),
            "sent_wall": round(time.time(), 3),
            "status": "pending",
            "code": None,
            "rtt_ms": None,
            "data": None,
            "meta": dict(meta or {}),
        }
        with self._lock:
            self._pending[(str(service), int(req_id))] = rec
        return int(req_id)

    def resolve(
        self,
        service: str,
        req_id: int,
        code: int,
        data: str = "",
        now: float | None = None,
    ) -> dict[str, Any] | None:
        now = time.monotonic() if now is None else now
        key = (str(service), int(req_id))
        with self._lock:
            rec = self._pending.pop(key, None)
            if rec is None:
                return None
            rec["code"] = int(code)
            rec["code_name"] = decode_error_code(int(code))
            rec["status"] = "ok" if int(code) == 0 else "error"
            rec["rtt_ms"] = round(max(0.0, (now - rec["sent_mono"]) * 1000.0), 1)
            rec["data"] = data[:300] if isinstance(data, str) else str(data)[:300]
            self._history.append(rec)
            return dict(rec)

    def check_timeouts(self, now: float | None = None) -> list[dict[str, Any]]:
        now = time.monotonic() if now is None else now
        timed_out = []
        with self._lock:
            expired_keys = [
                k for k, v in self._pending.items()
                if (now - v["sent_mono"]) > self._reply_timeout
            ]
            for k in expired_keys:
                rec = self._pending.pop(k)
                rec["status"] = "timeout"
                rec["code"] = 3104
                rec["code_name"] = decode_error_code(3104)
                rec["rtt_ms"] = round((now - rec["sent_mono"]) * 1000.0, 1)
                self._history.append(rec)
                timed_out.append(dict(rec))
        return timed_out

    def snapshot(self, limit: int = 25) -> dict[str, Any]:
        with self._lock:
            pend = [
                {k: v for k, v in r.items() if k != "sent_mono"}
                for r in self._pending.values()
            ]
            hist = [
                {k: v for k, v in r.items() if k != "sent_mono"}
                for r in list(self._history)[-limit:]
            ]
        return {"pending": pend, "history": list(reversed(hist))}


class ThermalMonitor:
    """Motor thermal + fault monitor with hysteresis (prevents alert flicker)."""

    def __init__(self, warn_c: float = 55.0, hot_c: float = 75.0, hyst_c: float = 3.0):
        self.warn_c = float(warn_c)
        self.hot_c = float(hot_c)
        self.hyst_c = float(hyst_c)
        self.level = "ok"  # ok | warn | hot
        self.hottest_temp = 0.0
        self.hottest_motor = ""
        self.fault_ids: set[int] = set()

    def update(self, motors: list[dict[str, Any]]) -> list[tuple[str, str]]:
        """Process motor list and return list of (event_level, message) transitions."""
        events: list[tuple[str, str]] = []
        if not motors:
            return events

        best_t = -999.0
        best_name = ""
        cur_faults: set[int] = set()
        for m in motors:
            t_val = float(max(m.get("surface", 0), m.get("winding", 0), m.get("avg", 0)))
            if t_val > best_t:
                best_t = t_val
                best_name = str(m.get("motor_name", f"Motor {m.get('motor_id', '?')}"))
            if int(m.get("motorstate", 0) or 0) != 0:
                cur_faults.add(int(m["motor_id"]))

        self.hottest_temp = round(best_t, 1)
        self.hottest_motor = best_name

        was = self.level
        if best_t >= self.hot_c:
            now = "hot"
        elif best_t >= self.warn_c:
            now = "hot" if (was == "hot" and best_t > self.hot_c - self.hyst_c) else "warn"
        else:
            if was == "hot" and best_t > self.hot_c - self.hyst_c:
                now = "hot"
            elif was != "ok" and best_t > self.warn_c - self.hyst_c:
                now = "warn"
            else:
                now = "ok"

        if now != was:
            self.level = now
            if now == "hot":
                events.append(("error", f"Motor {best_name} critical temperature {best_t:.0f} C (>= {self.hot_c:.0f} C): damp and cool"))
            elif now == "warn":
                events.append(("warn", f"Motor {best_name} warm at {best_t:.0f} C (>= {self.warn_c:.0f} C)"))
            else:
                events.append(("info", f"Motor temperatures back to normal ({best_t:.0f} C)"))

        new_faults = cur_faults - self.fault_ids
        cleared_faults = self.fault_ids - cur_faults
        if new_faults:
            events.append(("error", f"Motor fault bitmask active on motor IDs {sorted(new_faults)}"))
        elif cleared_faults and not cur_faults:
            events.append(("info", "All motor fault flags cleared"))
        self.fault_ids = cur_faults
        return events


class BatteryMonitor:
    """18S BMS SoC & cell-imbalance monitor with hysteresis."""

    def __init__(self, warn_pct: float = 20.0, crit_pct: float = 10.0, hyst_pct: float = 2.0, delta_warn_mv: int = 80):
        self.warn_pct = float(warn_pct)
        self.crit_pct = float(crit_pct)
        self.hyst_pct = float(hyst_pct)
        self.delta_warn_mv = int(delta_warn_mv)
        self.level = "ok"  # ok | low | critical
        self.imbalance_warn = False

    def update(self, bms: dict[str, Any] | None) -> list[tuple[str, str]]:
        events: list[tuple[str, str]] = []
        if not bms:
            return events
        soc = float(bms.get("soc", 100))
        was = self.level
        if soc <= self.crit_pct:
            now = "critical"
        elif soc <= self.warn_pct:
            now = "critical" if (was == "critical" and soc <= self.crit_pct + self.hyst_pct) else "low"
        else:
            now = was if (was != "ok" and soc <= self.warn_pct + self.hyst_pct) else "ok"

        if now != was:
            self.level = now
            if now == "critical":
                events.append(("error", f"Battery CRITICAL at {soc:.0f}% (<= {self.crit_pct:.0f}%): land/damp and recharge immediately"))
            elif now == "low" and was == "ok":
                events.append(("warn", f"Battery low at {soc:.0f}% (<= {self.warn_pct:.0f}%)"))
            elif now == "ok":
                events.append(("info", f"Battery back at {soc:.0f}%"))

        delta = int(bms.get("cell_delta_mv", 0) or 0)
        imb_now = delta >= self.delta_warn_mv
        if imb_now and not self.imbalance_warn:
            events.append(("warn", f"18S BMS cell imbalance {delta} mV (>= {self.delta_warn_mv} mV)"))
        self.imbalance_warn = imb_now
        return events


class SafetyInterlock:
    """Centralized safety state machine for Unitree H2 operation."""

    def __init__(self, config: SafetyConfig | None = None):
        self.cfg = config or SafetyConfig()
        self.lock = Lock()
        self.estop: bool = False
        self.estop_reason: str = ""
        self.fsm_id: int | None = None
        self.pending_fsm: dict[str, Any] | None = None
        self.fsm_sent_t: float = -1e9
        self.external_seen: tuple[int, int] | None = None  # (fsm_id, count)
        self.dynamic_loco_fsms: set[int] = set(DEFAULT_LOCOMOTION_FSMS)

        # Velocity & dead-man watchdog state
        self.vel_req: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.vel_req_t: float = -1e9
        self.vel_sending: bool = False
        self.odom_vx: float = 0.0
        self.odom_vy: float = 0.0
        self.odom_omega: float = 0.0
        self.odom_t: float = -1e9

        # StopMove confirmation tracking (mirrors cmd_vel_bridge.py)
        self.stop_pending_id: int | None = None
        self.stop_deadline: float = 0.0
        self.stop_attempts: int = 0
        self.stop_gave_up: bool = False

    def register_dynamic_fsms(self, fsm_map: dict[int, str]) -> None:
        with self.lock:
            for fid, fname in fsm_map.items():
                if any(tok in fname.lower() for tok in ("walk", "run", "loco", "move")):
                    self.dynamic_loco_fsms.add(int(fid))

    def is_locomotion_fsm(self, fsm_id: int | None) -> bool:
        if fsm_id is None:
            return False
        return int(fsm_id) in self.dynamic_loco_fsms

    def update_odometry(self, vx: float, vy: float, omega: float, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self.lock:
            self.odom_vx = float(vx)
            self.odom_vy = float(vy)
            self.odom_omega = float(omega)
            self.odom_t = float(now)

    def _moving_reason_unlocked(self, now: float) -> str:
        if self.vel_sending and any(abs(v) > 1e-4 for v in self.vel_req):
            return "velocity teleop is active"
        if (now - self.odom_t) < 0.6:
            lin = math.hypot(self.odom_vx, self.odom_vy)
            if lin > self.cfg.moving_linear_thresh:
                return f"robot linear speed is {lin:.2f} m/s (> {self.cfg.moving_linear_thresh:.2f} m/s)"
            if abs(self.odom_omega) > self.cfg.moving_yaw_thresh:
                return f"robot yaw rate is {abs(self.odom_omega):.2f} rad/s (> {self.cfg.moving_yaw_thresh:.2f} rad/s)"
        return ""

    def robot_moving_reason(self, now: float | None = None) -> str:
        now = time.monotonic() if now is None else now
        with self.lock:
            return self._moving_reason_unlocked(now)

    def check_fsm_transition(self, target_fsm: int, confirmed: bool = False, now: float | None = None) -> tuple[bool, str]:
        now = time.monotonic() if now is None else now
        target = int(target_fsm)
        spec = H2_FSM_MODES.get(target, {
            "name": f"FSM {target}",
            "requires_still": True,
            "confirm": False,
            "allowed_during_estop": False,
        })
        with self.lock:
            if self.estop and not spec.get("allowed_during_estop", False):
                return False, f"E-Stop is latched: release E-Stop before switching to {spec['name']} (FSM {target})"
            if spec.get("confirm", False) and not confirmed:
                return False, f"{spec['name']} (FSM {target}) requires explicit confirmation (confirmed=true)"
            if spec.get("requires_still", True):
                why = self._moving_reason_unlocked(now)
                if why:
                    return False, f"Cannot switch to {spec['name']} while {why}; stop first"
            return True, ""

    def mark_fsm_sent(self, target_fsm: int, req_id: int, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self.lock:
            self.fsm_sent_t = now
            self.pending_fsm = {"fsm_id": int(target_fsm), "req_id": int(req_id), "t": now}
            if not self.is_locomotion_fsm(target_fsm):
                self.vel_req = (0.0, 0.0, 0.0)
                self.vel_sending = False

    def on_fsm_response(self, req_id: int, code: int) -> None:
        with self.lock:
            p = self.pending_fsm
            if p is None or p["req_id"] != int(req_id):
                return
            self.pending_fsm = None
            if int(code) == 0:
                self.fsm_id = p["fsm_id"]

    def sync_external_fsm(self, reported_fsm: int | None, now: float | None = None) -> tuple[bool, int | None]:
        """Follow external FSM changes (e.g. physical RC) after 2 equal readings outside 3s blanking."""
        if reported_fsm is None:
            return False, None
        now = time.monotonic() if now is None else now
        rep = int(reported_fsm)
        with self.lock:
            if rep == self.fsm_id:
                self.external_seen = None
                return False, None
            if self.pending_fsm is not None or (now - self.fsm_sent_t) < self.cfg.external_fsm_blanking:
                return False, None
            prev_id, cnt = self.external_seen if self.external_seen else (None, 0)
            if prev_id == rep:
                cnt += 1
            else:
                cnt = 1
            self.external_seen = (rep, cnt)
            if cnt < self.cfg.external_fsm_confirm_samples:
                return False, None
            old = self.fsm_id
            self.fsm_id = rep
            self.external_seen = None
            if not self.is_locomotion_fsm(rep):
                self.vel_req = (0.0, 0.0, 0.0)
                self.vel_sending = False
            return old is not None, old

    def check_velocity_command(
        self,
        vx: float,
        vy: float,
        omega: float,
        now: float | None = None,
    ) -> tuple[bool, tuple[float, float, float], str]:
        now = time.monotonic() if now is None else now
        for name, v in (("vx", vx), ("vy", vy), ("omega", omega)):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                return False, (0.0, 0.0, 0.0), f"Invalid non-finite {name}"

        clamped = (
            max(-self.cfg.max_vx, min(self.cfg.max_vx, float(vx))),
            max(-self.cfg.max_vy, min(self.cfg.max_vy, float(vy))),
            max(-self.cfg.max_omega, min(self.cfg.max_omega, float(omega))),
        )
        nonzero = any(abs(v) > 1e-4 for v in clamped)

        with self.lock:
            if self.estop:
                return False, (0.0, 0.0, 0.0), "Velocity blocked: E-Stop is latched"
            if nonzero and not self.is_locomotion_fsm(self.fsm_id):
                fname = H2_FSM_MODES.get(self.fsm_id or -1, {}).get("name", f"FSM {self.fsm_id}")
                return (
                    False,
                    (0.0, 0.0, 0.0),
                    f"Velocity blocked in {fname}: switch to Walk (601) or Std Loco (701/703) first",
                )
            if nonzero:
                self.vel_req = clamped
                self.vel_req_t = now
                self.vel_sending = True
                self.stop_pending_id = None
                self.stop_attempts = 0
                self.stop_gave_up = False
            else:
                self.vel_req = (0.0, 0.0, 0.0)
                self.vel_req_t = now
                self.vel_sending = False
            return True, clamped, ""

    def check_action_command(
        self,
        kind: str,
        cmd_id: Any,
        confirmed: bool = False,
        now: float | None = None,
    ) -> tuple[bool, str]:
        now = time.monotonic() if now is None else now
        with self.lock:
            if kind == "rc":
                spec = RC_COMMANDS.get(str(cmd_id))
                if spec is None:
                    return False, f"Unknown RC command: {cmd_id}"
                if spec.get("priority") == "estop":
                    return True, ""
                if self.estop:
                    return False, f"RC command '{spec['label']}' blocked while E-Stop is latched"
                if spec.get("confirm") and not confirmed:
                    return False, f"RC command '{spec['label']}' requires confirmation (confirmed=true)"
                if spec.get("requires_still"):
                    why = self._moving_reason_unlocked(now)
                    if why:
                        return False, f"Cannot trigger '{spec['label']}' while {why}"
                return True, ""

            if kind == "arm_action":
                aid = int(cmd_id)
                if self.estop and aid != 99:
                    return False, "Arm actions blocked while E-Stop is latched (only Release Arm #99 allowed)"
                return True, ""

            if kind == "motion_release":
                if self.estop:
                    return False, "MotionSwitcher ReleaseMode blocked while E-Stop is latched"
                if not confirmed:
                    return False, "MotionSwitcher ReleaseMode (1003) disables high-level balance: confirmation required"
                why = self._moving_reason_unlocked(now)
                if why:
                    return False, f"Cannot release motion control while {why}"
                return True, ""

            if kind == "service_switch":
                name, switch = cmd_id
                if not switch and name == "ai_sport":
                    if not confirmed:
                        return False, "Disabling ai_sport stops balance control: confirmation required"
                    why = self._moving_reason_unlocked(now)
                    if why:
                        return False, f"Cannot disable ai_sport while {why}"
                return True, ""

            if kind in ("punch", "arm_task", "balance_mode", "speed_mode", "height", "arm_sdk"):
                if self.estop:
                    return False, f"Command '{kind}' blocked while E-Stop is latched"
                return True, ""

            return True, ""

    def engage_estop(self, reason: str = "Operator E-Stop", now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self.lock:
            self.estop = True
            self.estop_reason = reason
            self.vel_req = (0.0, 0.0, 0.0)
            self.vel_sending = False
            self.stop_pending_id = None
            self.stop_attempts = 0
            self.stop_gave_up = False
            self.fsm_sent_t = now

    def release_estop(self) -> tuple[bool, str]:
        with self.lock:
            if not self.estop:
                return True, "E-Stop was not active"
            self.estop = False
            self.estop_reason = ""
            return True, "E-Stop released (robot stays in safe posture until commanded)"

    def watchdog_tick(self, now: float | None = None) -> str | None:
        """Return 'send_stop', 'retry_stop', 'stop_failed', or None."""
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.vel_sending and (now - self.vel_req_t) > self.cfg.teleop_timeout:
                self.vel_sending = False
                self.vel_req = (0.0, 0.0, 0.0)
                return "send_stop"
            if self.stop_pending_id is not None and not self.stop_gave_up and now > self.stop_deadline:
                if self.stop_attempts < self.cfg.max_stop_attempts:
                    return "retry_stop"
                self.stop_gave_up = True
                return "stop_failed"
            return None

    def mark_stop_sent(self, req_id: int, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self.lock:
            self.stop_pending_id = int(req_id)
            self.stop_deadline = now + self.cfg.stop_retry_period
            self.stop_attempts += 1

    def on_stop_response(self, req_id: int, code: int) -> bool:
        with self.lock:
            if self.stop_pending_id is None or int(req_id) != self.stop_pending_id:
                return False
            self.stop_pending_id = None
            self.stop_attempts = 0
            self.stop_gave_up = False
            return True

    def status_dict(self, now: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now is None else now
        with self.lock:
            spec = H2_FSM_MODES.get(self.fsm_id or -1, {})
            return {
                "estop": self.estop,
                "estop_reason": self.estop_reason,
                "fsm_id": self.fsm_id,
                "fsm_name": spec.get("name", f"FSM {self.fsm_id}" if self.fsm_id is not None else "Unknown"),
                "allows_velocity": self.is_locomotion_fsm(self.fsm_id) and not self.estop,
                "pending_fsm": dict(self.pending_fsm) if self.pending_fsm else None,
                "vel_sending": self.vel_sending,
                "vel_req": [round(v, 3) for v in self.vel_req],
                "moving_reason": self._moving_reason_unlocked(now),
                "limits": {
                    "max_vx": self.cfg.max_vx,
                    "max_vy": self.cfg.max_vy,
                    "max_omega": self.cfg.max_omega,
                    "teleop_timeout": self.cfg.teleop_timeout,
                },
            }
