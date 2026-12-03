"""Core H2 status & command controller tying together transport, safety, RC, and hands."""
from __future__ import annotations

import json
import os
import queue
import socket
import time
from threading import Event, Lock, Thread
from typing import Any

try:
    import psutil
except ImportError:  # pragma: no cover
    psutil = None

from .api_catalog import (
    ARM_ACTIONS,
    ARM_API_EXECUTE_ACTION,
    ARM_API_GET_ACTION_LIST,
    BRAINCO_FINGER_NAMES,
    BRAINCO_PRESETS,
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
    SPORT_API_GET_ARM_SDK_STATUS,
    SPORT_API_GET_AVAILABLE_FSM_IDS,
    SPORT_API_GET_BALANCE_MODE,
    SPORT_API_GET_FSM_ID,
    SPORT_API_GET_FSM_MODE,
    SPORT_API_SET_ARM_SDK_STATUS,
    SPORT_API_SET_ARM_TASK,
    SPORT_API_SET_BALANCE_MODE,
    SPORT_API_SET_FSM_ID,
    SPORT_API_SET_PUNCH_API,
    SPORT_API_SET_SPEED_MODE,
    SPORT_API_SET_STAND_HEIGHT,
    SPORT_API_SET_SWING_HEIGHT,
    SPORT_API_SET_VELOCITY,
    VOICE_API_GET_VOLUME,
    VOICE_API_SET_RGB_LED,
    VOICE_API_SET_VOLUME,
    VOICE_API_STOP_PLAY,
    VOICE_API_TTS,
    build_arm_action_payload,
    build_arm_sdk_payload,
    build_arm_task_payload,
    build_balance_mode_payload,
    build_led_payload,
    build_motion_select_payload,
    build_punch_payload,
    build_service_switch_payload,
    build_set_fsm_payload,
    build_speed_mode_payload,
    build_stand_height_payload,
    build_swing_height_payload,
    build_tts_payload,
    build_velocity_payload,
    build_volume_payload,
    decode_error_code,
    export_catalog,
    keys_to_mask,
    validate_finite_float,
    validate_int,
)
from .safety import (
    BatteryMonitor,
    EventLog,
    RequestTracker,
    SafetyConfig,
    SafetyInterlock,
    ThermalMonitor,
)
from .transports.base import BaseTransport


def collect_pc2_metrics() -> dict[str, Any]:
    """Collect local PC2 compute telemetry via psutil and /sys/class/thermal."""
    info: dict[str, Any] = {
        "hostname": socket.gethostname(),
        "cpu_percent": None,
        "cpu_count": os.cpu_count(),
        "memory_percent": None,
        "memory_used_gb": None,
        "memory_total_gb": None,
        "disk_percent": None,
        "disk_free_gb": None,
        "uptime_sec": None,
        "cpu_temp_c": None,
        "ips": {},
    }
    if psutil is not None:
        try:
            info["cpu_percent"] = round(psutil.cpu_percent(interval=None), 1)
            vm = psutil.virtual_memory()
            info["memory_percent"] = round(vm.percent, 1)
            info["memory_used_gb"] = round(vm.used / (1024 ** 3), 1)
            info["memory_total_gb"] = round(vm.total / (1024 ** 3), 1)
            du = psutil.disk_usage("/")
            info["disk_percent"] = round(du.percent, 1)
            info["disk_free_gb"] = round(du.free / (1024 ** 3), 1)
            info["uptime_sec"] = int(time.time() - psutil.boot_time())
            for iface, addrs in psutil.net_if_addrs().items():
                if iface == "lo":
                    continue
                for addr in addrs:
                    if addr.family == socket.AF_INET:
                        info["ips"][iface] = addr.address
                        break
        except Exception:
            pass
    try:
        thermal_base = "/sys/class/thermal"
        if os.path.isdir(thermal_base):
            best = None
            for entry in sorted(os.listdir(thermal_base)):
                if not entry.startswith("thermal_zone"):
                    continue
                t_file = os.path.join(thermal_base, entry, "type")
                v_file = os.path.join(thermal_base, entry, "temp")
                if not (os.path.isfile(t_file) and os.path.isfile(v_file)):
                    continue
                with open(t_file, "r") as f:
                    ztype = f.read().strip()
                with open(v_file, "r") as f:
                    raw = int(f.read().strip())
                if raw <= 0:
                    continue
                tc = round(raw / 1000.0, 1)
                if "x86_pkg" in ztype or "coretemp" in ztype:
                    best = tc
                    break
                if best is None:
                    best = tc
            info["cpu_temp_c"] = best
    except Exception:
        pass
    return info


READONLY_RPCS: frozenset[tuple[str, int]] = frozenset({
    ("sport", 7001),
    ("sport", 7002),
    ("sport", 7003),
    ("sport", 7004),
    ("sport", 7005),
    ("sport", 7006),
    ("sport", 7007),
    ("sport", 7008),
    ("arm", 7107),
    ("voice", 1005),
    ("motion_switcher", 1001),
    ("motion_switcher", 1005),
    ("robot_state", 1003),
    ("robot_state", 1005),
    ("robot_state", 1006),
})


class H2DashboardController:
    """Coordinates telemetry, safety interlocks, RPC tracking, RC & hand sequences."""

    def __init__(
        self,
        transport: BaseTransport,
        interface: str = "eth0",
        safety_config: SafetyConfig | None = None,
        broadcast_cb=None,
        dry_run: bool = False,
    ):
        self.transport = transport
        self.interface = interface
        self.dry_run = bool(dry_run)
        self.safety = SafetyInterlock(safety_config)
        self.tracker = RequestTracker(reply_timeout=self.safety.cfg.reply_timeout)
        self.thermal = ThermalMonitor(
            warn_c=self.safety.cfg.motor_warn_temp,
            hot_c=self.safety.cfg.motor_hot_temp,
            hyst_c=self.safety.cfg.motor_temp_hyst,
        )
        self.battery = BatteryMonitor(
            warn_pct=self.safety.cfg.batt_warn_pct,
            crit_pct=self.safety.cfg.batt_crit_pct,
            hyst_pct=self.safety.cfg.batt_hyst_pct,
            delta_warn_mv=self.safety.cfg.cell_delta_warn_mv,
        )
        self.events = EventLog()
        self.broadcast_cb = broadcast_cb

        # Wire transport callbacks
        self.transport.on_telemetry = self._on_telemetry
        self.transport.on_api_response = self._on_api_response
        self.transport.on_log = lambda txt, lvl, src: self.events.add(txt, lvl, src)

        self._lock = Lock()
        self._stop_ev = Event()
        self._threads: list[Thread] = []
        self._state_dirty = False
        self._sse_clients: list[queue.Queue[str]] = []

        # Discovered firmware capabilities & latest telemetry
        self._dynamic_fsms: dict[int, str] = {}
        self._dynamic_arm_actions: list[dict[str, Any]] = []
        self._services_list: list[dict[str, Any]] = []
        self._pkg_version: dict[str, Any] | None = None
        self._tts_idx = 0
        self._vui_state: dict[str, Any] = {"volume": 70, "led_rgb": [56, 189, 248], "last_tts": None, "asr_log": []}
        self._pc2: dict[str, Any] = collect_pc2_metrics()
        self._motion_mode: dict[str, Any] = {
            "name": "--",
            "form": "",
            "fsm_id": None,
            "fsm_name": "--",
            "balance_mode": 0,
            "speed_mode": 1,
            "arm_sdk": False,
            "source": "pending",
        }
        self._telemetry: dict[str, Any] = {
            "temperatures": [],
            "positions": [],
            "timestamp": 0.0,
            "dds_connected": False,
            "dds_hz": 0.0,
            "lowstate_age": None,
            "simulate": transport.name == "sim",
            "imu_pelvis": None,
            "imu_torso": None,
            "bms": None,
            "mainboard": None,
            "odom": None,
            "hands": None,
            "arm_action": None,
            "lowstate_meta": {"mode_pr": None, "mode_machine": None, "tick": 0, "version": [0, 0]},
        }

        # Virtual RC state (active-only 50 Hz)
        self._rc_lock = Lock()
        self._rc_sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
        self._rc_sticks_ts = 0.0
        self._rc_raw_mask = 0
        self._rc_raw_names: list[str] = []
        self._rc_raw_ts = 0.0
        self._rc_seq_mask = 0
        self._rc_seq_id = 0
        self._rc_seq_cancel = Event()
        self._rc_active_cmd: dict[str, Any] | None = None
        self._rc_last_cmd: dict[str, Any] | None = None

        # Hand sequencer state
        self._hand_seq = {"left": 0, "right": 0}
        self._hand_last_cmd: dict[str, Any] | None = None

    # ------------------------------------------------------------------ Lifecycle
    def start(self, start_threads: bool = True) -> None:
        self.transport.start()
        if start_threads:
            self._stop_ev.clear()
            for fn, name in (
                (self._broadcast_loop, "h2-broadcast"),
                (self._poll_loop, "h2-poll"),
                (self._rc_tx_loop, "h2-rc-tx"),
            ):
                t = Thread(target=fn, daemon=True, name=name)
                t.start()
                self._threads.append(t)
        dry_note = ", DRY-RUN" if self.dry_run else ""
        self.events.add(f"H2 Dashboard started (transport={self.transport.name}, iface={self.interface}{dry_note})", "info", "system")

    def shutdown(self) -> None:
        self._stop_ev.set()
        # Safety stop on shutdown (mirrors cmd_vel_bridge.stop_on_exit)
        try:
            self.cmd_stop_move(reason="Server shutdown")
        except Exception:
            pass
        self.transport.stop()

    # ------------------------------------------------------------------ Telemetry & Response Callbacks
    def _on_telemetry(self, snap: dict[str, Any]) -> None:
        motors = snap.get("temperatures") or []
        bms = snap.get("bms")
        odom = snap.get("odom")
        mm = snap.get("motion_mode")

        for lvl, msg in self.thermal.update(motors):
            self.events.add(msg, lvl, "thermal")
        for lvl, msg in self.battery.update(bms):
            self.events.add(msg, lvl, "bms")
        if odom:
            self.safety.update_odometry(odom.get("vx", 0.0), odom.get("vy", 0.0), odom.get("omega", 0.0))

        with self._lock:
            for k in ("temperatures", "positions", "timestamp", "dds_connected", "dds_hz", "lowstate_age",
                      "simulate", "imu_pelvis", "imu_torso", "bms", "mainboard", "odom", "hands",
                      "arm_action", "lowstate_meta"):
                if k in snap and snap[k] is not None:
                    self._telemetry[k] = snap[k]
            if snap.get("services"):
                self._services_list = snap["services"]
            if snap.get("vui"):
                self._vui_state.update(snap["vui"])
            if mm:
                self._motion_mode.update(mm)
                if mm.get("fsm_id") is not None:
                    changed, old_fsm = self.safety.sync_external_fsm(mm["fsm_id"])
                    if changed:
                        fname = H2_FSM_MODES.get(mm["fsm_id"], {}).get("name", f"FSM {mm['fsm_id']}")
                        self.events.add(
                            f"External FSM change detected: {old_fsm} -> {mm['fsm_id']} ({fname})",
                            "warn",
                            "safety",
                        )
            self._state_dirty = True

    def _on_api_response(self, service: str, req_id: int, code: int, data: str) -> None:
        rec = self.tracker.resolve(service, req_id, code, data)
        if service == "sport":
            self.safety.on_fsm_response(req_id, code)
            self.safety.on_stop_response(req_id, code)

        # Parse informative GET/SET replies to update live state
        try:
            js = json.loads(data) if data else {}
        except Exception:
            js = {}

        if code == 0 and isinstance(js, dict):
            if service == "sport" and rec is not None:
                api_id = rec["api_id"]
                if api_id == SPORT_API_GET_FSM_ID and js.get("data") is not None:
                    fid = int(js["data"])
                    changed, old = self.safety.sync_external_fsm(fid)
                    if self.safety.fsm_id is None:
                        self.safety.fsm_id = fid
                    elif changed:
                        self.events.add(f"Robot FSM synced externally: {old} -> {fid}", "warn", "safety")
                    with self._lock:
                        self._motion_mode["fsm_id"] = fid
                        self._motion_mode["fsm_name"] = H2_FSM_MODES.get(fid, {}).get("name", self._dynamic_fsms.get(fid, f"FSM {fid}"))
                elif api_id == SPORT_API_GET_BALANCE_MODE and js.get("data") is not None:
                    with self._lock:
                        self._motion_mode["balance_mode"] = int(js["data"])
                elif api_id == SPORT_API_GET_ARM_SDK_STATUS and js.get("data") is not None:
                    with self._lock:
                        self._motion_mode["arm_sdk"] = bool(js["data"])
                elif api_id == SPORT_API_GET_AVAILABLE_FSM_IDS and "ids" in js and "names" in js:
                    fmap = {int(i): str(n) for i, n in zip(js["ids"], js["names"])}
                    self.safety.register_dynamic_fsms(fmap)
                    with self._lock:
                        self._dynamic_fsms = fmap
                elif api_id == SPORT_API_SET_FSM_ID and js.get("data") is not None:
                    with self._lock:
                        fid = int(js["data"])
                        self._motion_mode["fsm_id"] = fid
                        self._motion_mode["fsm_name"] = H2_FSM_MODES.get(fid, {}).get("name", self._dynamic_fsms.get(fid, f"FSM {fid}"))
            elif service == "arm" and rec is not None and rec["api_id"] == ARM_API_GET_ACTION_LIST:
                if isinstance(js.get("actions"), list):
                    with self._lock:
                        self._dynamic_arm_actions = js["actions"]
            elif service == "voice" and rec is not None:
                if rec["api_id"] == VOICE_API_GET_VOLUME and "volume" in js:
                    with self._lock:
                        self._vui_state["volume"] = int(js["volume"])
            elif service == "motion_switcher" and "name" in js:
                with self._lock:
                    self._motion_mode["name"] = js.get("name") or "Developer / Released"
                    self._motion_mode["form"] = str(js.get("form", ""))
            elif service == "robot_state" and rec is not None and rec["api_id"] == RS_API_GET_PKG_VERSION:
                with self._lock:
                    self._pkg_version = js
        elif code == 0 and isinstance(js, list) and service == "robot_state":
            with self._lock:
                self._services_list = js

        # Log non-polling RPC responses (skip noisy background GET polls when code == 0)
        if rec is not None:
            is_bg_poll = rec["meta"].get("bg_poll", False)
            if code != 0:
                self.events.add(
                    f"[{service}] {rec['label']} (api {rec['api_id']}, id {req_id}) FAILED: "
                    f"{decode_error_code(code)} ({code})",
                    "error",
                    "rpc",
                    {"service": service, "api_id": rec["api_id"], "req_id": req_id, "code": code},
                )
            elif not is_bg_poll:
                self.events.add(
                    f"[{service}] {rec['label']} (api {rec['api_id']}, id {req_id}) OK ({rec['rtt_ms']} ms)",
                    "rpc",
                    "rpc",
                    {"service": service, "api_id": rec["api_id"], "req_id": req_id, "code": 0, "rtt_ms": rec["rtt_ms"]},
                )
        with self._lock:
            self._state_dirty = True

    # ------------------------------------------------------------------ Internal Dispatch
    def _send_rpc(
        self,
        service: str,
        api_id: int,
        label: str,
        parameter: str = "",
        noreply: bool = False,
        bg_poll: bool = False,
    ) -> dict[str, Any]:
        req_id = self.tracker.next_id()
        if self.dry_run and (service, int(api_id)) not in READONLY_RPCS:
            self.events.add(
                f"[DRY-RUN] Suppressed {service}:{api_id} ({label}) param={parameter or '{}'}",
                "warn",
                "dry_run",
            )
            with self._lock:
                self._state_dirty = True
            return {"ok": True, "dry_run": True, "service": service, "api_id": api_id, "req_id": req_id, "label": label}
        if not noreply:
            self.tracker.register(service, api_id, label, req_id=req_id, meta={"bg_poll": bg_poll})
        ok = self.transport.send_api_request(service, api_id, req_id, parameter=parameter, noreply=noreply)
        if not ok:
            if not noreply:
                self.tracker.resolve(service, req_id, 3102, '{"error":"transport send failed"}')
            return {"ok": False, "error": f"Failed to publish on {service} ({self.transport.name})", "req_id": req_id}
        return {"ok": True, "service": service, "api_id": api_id, "req_id": req_id, "label": label}

    # ------------------------------------------------------------------ Background Loops
    def _broadcast_loop(self) -> None:
        interval = 1.0 / 12.0
        last_emit = 0.0
        while not self._stop_ev.is_set():
            time.sleep(interval)
            now = time.monotonic()

            # Check dead-man velocity watchdog
            wd = self.safety.watchdog_tick(now)
            if wd == "send_stop":
                self._dispatch_confirmed_stop("Dead-man velocity timeout (0.4 s silence)")
            elif wd == "retry_stop":
                self._dispatch_confirmed_stop("Retrying unconfirmed StopMove")
            elif wd == "stop_failed":
                self.events.add("StopMove NOT confirmed after 3 attempts — check robot link & physical RC", "error", "safety")

            # Check RPC reply timeouts
            for rec in self.tracker.check_timeouts(now):
                if not rec["meta"].get("bg_poll"):
                    self.events.add(
                        f"[{rec['service']}] {rec['label']} (api {rec['api_id']}, id {rec['id']}) timed out after 2.5 s",
                        "warn",
                        "rpc",
                    )

            with self._lock:
                should_emit = self._state_dirty or (now - last_emit >= 1.0)
                if should_emit:
                    self._state_dirty = False
            if should_emit:
                last_emit = now
                payload = self.get_status_payload()
                if self.broadcast_cb:
                    try:
                        self.broadcast_cb("motor_update", payload)
                    except Exception:
                        pass
                self._push_sse(payload)

    def _poll_loop(self) -> None:
        if psutil is not None:
            try:
                psutil.cpu_percent(interval=None)
            except Exception:
                pass
        first = True
        while not self._stop_ev.is_set():
            pc2 = collect_pc2_metrics()
            with self._lock:
                self._pc2 = pc2
            # Poll key robot state via unitree_api
            self._send_rpc("sport", SPORT_API_GET_FSM_ID, "GetFsmId", "{}", bg_poll=True)
            self._send_rpc("sport", SPORT_API_GET_BALANCE_MODE, "GetBalanceMode", "{}", bg_poll=True)
            self._send_rpc("sport", SPORT_API_GET_ARM_SDK_STATUS, "GetArmSdkStatus", "{}", bg_poll=True)
            self._send_rpc("motion_switcher", MS_API_CHECK_MODE, "CheckMode", "{}", bg_poll=True)
            self._send_rpc("robot_state", RS_API_SERVICE_LIST, "ServiceList", "{}", bg_poll=True)
            if first:
                first = False
                self._send_rpc("sport", SPORT_API_GET_AVAILABLE_FSM_IDS, "GetAvailableFsmIds", "{}", bg_poll=True)
                self._send_rpc("arm", ARM_API_GET_ACTION_LIST, "GetActionList", "{}", bg_poll=True)
                self._send_rpc("voice", VOICE_API_GET_VOLUME, "GetVolume", "{}", bg_poll=True)
                self._send_rpc("robot_state", RS_API_GET_PKG_VERSION, "GetPkgVersion", "{}", bg_poll=True)
            self._stop_ev.wait(2.5)

    def _rc_tx_loop(self) -> None:
        period = 0.02  # 50 Hz
        tail_zero_frames = 0
        while not self._stop_ev.is_set():
            mono = time.monotonic()
            with self._rc_lock:
                if self._rc_sticks_ts > 0 and (mono - self._rc_sticks_ts) > 0.6:
                    self._rc_sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
                    self._rc_sticks_ts = 0.0
                if self._rc_raw_mask != 0 and self._rc_raw_ts > 0 and (mono - self._rc_raw_ts) > 6.0:
                    self._rc_raw_mask = 0
                    self._rc_raw_names = []
                    self._rc_raw_ts = 0.0
                lx, ly, rx, ry = self._rc_sticks["lx"], self._rc_sticks["ly"], self._rc_sticks["rx"], self._rc_sticks["ry"]
                keys = (self._rc_seq_mask | self._rc_raw_mask) & 0xFFFF
            active = (keys != 0) or any(abs(v) > 1e-3 for v in (lx, ly, rx, ry))
            if not self.dry_run:
                if active:
                    self.transport.send_rc_frame(lx, ly, rx, ry, keys)
                    tail_zero_frames = 8
                elif tail_zero_frames > 0:
                    self.transport.send_rc_frame(0.0, 0.0, 0.0, 0.0, 0)
                    tail_zero_frames -= 1
            time.sleep(period)

    def _dispatch_confirmed_stop(self, reason: str) -> dict[str, Any]:
        res = self._send_rpc(
            "sport",
            SPORT_API_SET_VELOCITY,
            "StopMove",
            build_velocity_payload(0.0, 0.0, 0.0, 1.0),
            noreply=False,
        )
        if res.get("ok"):
            self.safety.mark_stop_sent(res["req_id"])
            self.events.add(f"{reason}: StopMove sent (id {res['req_id']})", "warn", "safety")
        return res

    # ------------------------------------------------------------------ Public Command API
    def cmd_set_fsm(self, fsm_id: Any, confirmed: bool = False) -> dict[str, Any]:
        try:
            fid = validate_int(fsm_id, "fsm_id", 0, 10000)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        allowed, reason = self.safety.check_fsm_transition(fid, confirmed=bool(confirmed))
        if not allowed:
            self.events.add(f"FSM {fid} blocked: {reason}", "warn", "safety")
            return {"ok": False, "error": reason, "blocked": True}
        fname = H2_FSM_MODES.get(fid, {}).get("name", self._dynamic_fsms.get(fid, f"FSM {fid}"))
        res = self._send_rpc("sport", SPORT_API_SET_FSM_ID, f"SetFsmId({fid}: {fname})", build_set_fsm_payload(fid))
        if res.get("ok") and not res.get("dry_run"):
            self.safety.mark_fsm_sent(fid, res["req_id"])
            if fid not in (601, 701, 703):
                # Ensure zero velocity when leaving locomotion
                self._send_rpc("sport", SPORT_API_SET_VELOCITY, "StopMove", build_velocity_payload(0.0, 0.0, 0.0, 1.0), noreply=True)
        return res

    def cmd_set_velocity(self, vx: Any, vy: Any, omega: Any, duration: Any = 0.6) -> dict[str, Any]:
        try:
            vx_f = validate_finite_float(vx, "vx", -5.0, 5.0)
            vy_f = validate_finite_float(vy, "vy", -5.0, 5.0)
            om_f = validate_finite_float(omega, "omega", -5.0, 5.0)
            dur_f = validate_finite_float(duration, "duration", 0.05, 10.0)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}

        allowed, (cx, cy, com), reason = self.safety.check_velocity_command(vx_f, vy_f, om_f)
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        res = self._send_rpc(
            "sport",
            SPORT_API_SET_VELOCITY,
            f"SetVelocity({cx:.2f}, {cy:.2f}, {com:.2f})",
            build_velocity_payload(cx, cy, com, dur_f),
            noreply=True,
        )
        res["clamped"] = [cx, cy, com]
        return res

    def cmd_stop_move(self, reason: str = "Operator StopMove") -> dict[str, Any]:
        self.safety.check_velocity_command(0.0, 0.0, 0.0)
        return self._dispatch_confirmed_stop(reason)

    def cmd_estop(self, reason: str = "Operator E-Stop") -> dict[str, Any]:
        self.cmd_rc_cancel()
        self.set_rc_sticks(0.0, 0.0, 0.0, 0.0)
        self.set_rc_raw_keys([])
        self.safety.engage_estop(reason=reason)
        stop_res = self._dispatch_confirmed_stop("E-Stop")
        damp_res = self._send_rpc("sport", SPORT_API_SET_FSM_ID, "E-Stop Damp (FSM 1)", build_set_fsm_payload(1))
        if damp_res.get("ok"):
            self.safety.mark_fsm_sent(1, damp_res["req_id"])
        # Also send RC L2+B damping sequence as redundant safety channel
        self.cmd_rc("damping", confirmed=True, bypass_log=True)
        self.events.add(f"E-STOP ENGAGED ({reason}): StopMove + Damp (FSM 1) + RC L2+B sent", "error", "safety")
        return {"ok": True, "estop": True, "stop": stop_res, "damp": damp_res}

    def cmd_release_estop(self) -> dict[str, Any]:
        ok, msg = self.safety.release_estop()
        self.events.add(msg, "warn", "safety")
        return {"ok": ok, "estop": False, "message": msg}

    def cmd_set_balance_mode(self, mode: Any) -> dict[str, Any]:
        allowed, reason = self.safety.check_action_command("balance_mode", mode)
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        try:
            bm = validate_int(mode, "balance_mode", 0, 1)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return self._send_rpc("sport", SPORT_API_SET_BALANCE_MODE, f"SetBalanceMode({bm})", build_balance_mode_payload(bm))

    def cmd_set_height(self, kind: str, value: Any) -> dict[str, Any]:
        allowed, reason = self.safety.check_action_command("height", kind)
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        try:
            if kind == "swing":
                payload = build_swing_height_payload(value)
                return self._send_rpc("sport", SPORT_API_SET_SWING_HEIGHT, f"SetSwingHeight({value})", payload)
            payload = build_stand_height_payload(value)
            return self._send_rpc("sport", SPORT_API_SET_STAND_HEIGHT, f"SetStandHeight({value})", payload)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}

    def cmd_set_speed_mode(self, mode: Any) -> dict[str, Any]:
        allowed, reason = self.safety.check_action_command("speed_mode", mode)
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        try:
            payload = build_speed_mode_payload(mode)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return self._send_rpc("sport", SPORT_API_SET_SPEED_MODE, f"SetSpeedMode({mode})", payload)

    def cmd_arm_task(self, task_id: Any) -> dict[str, Any]:
        allowed, reason = self.safety.check_action_command("arm_task", task_id)
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        try:
            tid = validate_int(task_id, "task_id", 0, 20)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return self._send_rpc("sport", SPORT_API_SET_ARM_TASK, f"SetArmTask({tid})", build_arm_task_payload(tid))

    def cmd_arm_sdk(self, enabled: Any) -> dict[str, Any]:
        if not isinstance(enabled, bool):
            return {"ok": False, "error": "enabled must be a boolean"}
        allowed, reason = self.safety.check_action_command("arm_sdk", enabled)
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        return self._send_rpc("sport", SPORT_API_SET_ARM_SDK_STATUS, f"SetArmSdk({enabled})", build_arm_sdk_payload(enabled))

    def cmd_punch(self, params: Any) -> dict[str, Any]:
        allowed, reason = self.safety.check_action_command("punch", params)
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        try:
            payload = build_punch_payload(params)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return self._send_rpc("sport", SPORT_API_SET_PUNCH_API, "SetPunchApi", payload)

    def cmd_arm_action(self, action_id: Any) -> dict[str, Any]:
        try:
            aid = validate_int(action_id, "action_id", 0, 999)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        allowed, reason = self.safety.check_action_command("arm_action", aid)
        if not allowed:
            self.events.add(f"Arm action #{aid} blocked: {reason}", "warn", "safety")
            return {"ok": False, "error": reason, "blocked": True}
        name = ARM_ACTIONS.get(aid, {}).get("label", f"Action #{aid}")
        return self._send_rpc("arm", ARM_API_EXECUTE_ACTION, f"ArmAction({aid}: {name})", build_arm_action_payload(aid))

    def cmd_vui_tts(self, text: Any, speaker_id: Any = 1) -> dict[str, Any]:
        try:
            self._tts_idx += 1
            payload = build_tts_payload(self._tts_idx, text, speaker_id)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return self._send_rpc("voice", VOICE_API_TTS, f"TTS(spk={speaker_id})", payload)

    def cmd_vui_stop_play(self) -> dict[str, Any]:
        return self._send_rpc("voice", VOICE_API_STOP_PLAY, "StopPlay", json.dumps({"app_name": "h2_dashboard"}))

    def cmd_vui_volume(self, volume: Any) -> dict[str, Any]:
        try:
            payload = build_volume_payload(volume)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return self._send_rpc("voice", VOICE_API_SET_VOLUME, f"SetVolume({volume})", payload)

    def cmd_vui_led(self, r: Any, g: Any, b: Any) -> dict[str, Any]:
        try:
            payload = build_led_payload(r, g, b)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        return self._send_rpc("voice", VOICE_API_SET_RGB_LED, f"LedControl({r},{g},{b})", payload)

    def cmd_motion_switcher(self, action: Any, mode_name: str = "", confirmed: bool = False) -> dict[str, Any]:
        act = str(action or "").lower()
        if act == "check":
            return self._send_rpc("motion_switcher", MS_API_CHECK_MODE, "CheckMode", "{}")
        if act == "select":
            try:
                payload = build_motion_select_payload(mode_name)
            except ValueError as exc:
                return {"ok": False, "error": str(exc)}
            return self._send_rpc("motion_switcher", MS_API_SELECT_MODE, f"SelectMode({mode_name})", payload)
        if act == "release":
            allowed, reason = self.safety.check_action_command("motion_release", None, confirmed=bool(confirmed))
            if not allowed:
                return {"ok": False, "error": reason, "blocked": True}
            return self._send_rpc("motion_switcher", MS_API_RELEASE_MODE, "ReleaseMode", "{}")
        return {"ok": False, "error": f"Unknown motion_switcher action: {action}"}

    def cmd_service_switch(self, name: Any, switch: Any, confirmed: bool = False) -> dict[str, Any]:
        if not isinstance(switch, bool):
            return {"ok": False, "error": "switch must be boolean"}
        try:
            payload = build_service_switch_payload(name, switch)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        allowed, reason = self.safety.check_action_command("service_switch", (str(name), switch), confirmed=bool(confirmed))
        if not allowed:
            return {"ok": False, "error": reason, "blocked": True}
        return self._send_rpc("robot_state", RS_API_SERVICE_SWITCH, f"ServiceSwitch({name} -> {'ON' if switch else 'OFF'})", payload)

    def cmd_raw_api(self, service: Any, api_id: Any, parameter: Any = "", noreply: bool = False) -> dict[str, Any]:
        svc = str(service or "")
        if svc not in SERVICES:
            return {"ok": False, "error": f"Unknown service '{svc}' (valid: {sorted(SERVICES)})"}
        try:
            aid = validate_int(api_id, "api_id", 1, 999999)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        param_str = json.dumps(parameter) if isinstance(parameter, (dict, list)) else str(parameter or "")
        if param_str:
            try:
                json.loads(param_str)
            except Exception as exc:
                return {"ok": False, "error": f"parameter must be valid JSON: {exc}"}
        return self._send_rpc(svc, aid, f"RawAPI({svc}:{aid})", param_str, noreply=bool(noreply))

    # ------------------------------------------------------------------ Virtual RC Commands
    def cmd_rc(self, cmd_id: Any, transport: str = "rc", confirmed: bool = False, bypass_log: bool = False) -> dict[str, Any]:
        cid = str(cmd_id or "")
        allowed, reason = self.safety.check_action_command("rc", cid, confirmed=bool(confirmed))
        if not allowed:
            self.events.add(f"RC '{cid}' blocked: {reason}", "warn", "safety")
            return {"ok": False, "error": reason, "blocked": True}
        spec = RC_COMMANDS[cid]

        if transport == "sdk" and "arm_action_id" in spec:
            return self.cmd_arm_action(spec["arm_action_id"])

        if self.dry_run:
            if not bypass_log:
                self.events.add(
                    f"[DRY-RUN] Suppressed RC '{spec['label']}' ({spec['combo']})",
                    "warn",
                    "dry_run",
                )
            with self._lock:
                self._state_dirty = True
            return {"ok": True, "dry_run": True, "command": cid, "label": spec["label"], "combo": spec["combo"], "duration": 0.0}

        keys = spec["keys"]
        mode = spec["mode"]
        if mode == "double_click":
            m = keys_to_mask(keys)
            stages = [(m, 0.10), (0, 0.10), (m, 0.10), (0, 0.14)]
        else:
            hold = 2.30 if mode == "long_2s" else 5.30 if mode == "long_5s" else 0.26
            if len(keys) >= 2:
                stages = [(keys_to_mask(keys[:-1]), 0.08), (keys_to_mask(keys), hold), (0, 0.14)]
            else:
                stages = [(keys_to_mask(keys), hold), (0, 0.14)]
        total_dur = sum(d for _, d in stages)

        with self._rc_lock:
            self._rc_seq_id += 1
            my_id = self._rc_seq_id
            self._rc_seq_cancel.set()
            cancel_ev = Event()
            self._rc_seq_cancel = cancel_ev
            self._rc_active_cmd = {
                "id": cid,
                "label": spec["label"],
                "combo": spec["combo"],
                "mode": mode,
                "duration": round(total_dur, 2),
                "elapsed": 0.0,
                "progress": 0.0,
                "started_at": time.time(),
            }

        self.transport.trigger_rc_sim_hint(cid)
        if not bypass_log:
            self.events.add(f"RC sequence started: {spec['label']} ({spec['combo']})", "info", "rc")

        def _runner():
            t0 = time.monotonic()
            cancelled = False
            try:
                for mask, dur in stages:
                    stage_end = time.monotonic() + dur
                    with self._rc_lock:
                        if self._rc_seq_id != my_id:
                            cancelled = True
                            break
                        self._rc_seq_mask = mask
                    while time.monotonic() < stage_end:
                        if cancel_ev.is_set() or self._stop_ev.is_set():
                            cancelled = True
                            break
                        elapsed = time.monotonic() - t0
                        with self._rc_lock:
                            if self._rc_seq_id == my_id and self._rc_active_cmd is not None:
                                self._rc_active_cmd["elapsed"] = round(elapsed, 2)
                                self._rc_active_cmd["progress"] = round(min(1.0, elapsed / total_dur), 3)
                        time.sleep(0.02)
                    if cancelled:
                        break
            finally:
                with self._rc_lock:
                    if self._rc_seq_id == my_id:
                        self._rc_seq_mask = 0
                        self._rc_active_cmd = None
                        self._rc_last_cmd = {
                            "id": cid,
                            "label": spec["label"],
                            "combo": spec["combo"],
                            "transport": f"rc ({self.transport.name})",
                            "status": "cancelled" if cancelled else "sent",
                            "timestamp": time.time(),
                        }

        Thread(target=_runner, daemon=True, name=f"rc-seq-{cid}").start()
        return {"ok": True, "command": cid, "label": spec["label"], "combo": spec["combo"], "duration": round(total_dur, 2)}

    def cmd_rc_cancel(self) -> dict[str, Any]:
        with self._rc_lock:
            self._rc_seq_id += 1
            self._rc_seq_cancel.set()
            self._rc_seq_mask = 0
            self._rc_active_cmd = None
        return {"ok": True}

    def set_rc_sticks(self, lx: Any, ly: Any, rx: Any, ry: Any) -> dict[str, float]:
        def _c(v):
            try:
                return validate_finite_float(v, "stick", -1.0, 1.0)
            except ValueError:
                return 0.0

        vals = {"lx": _c(lx), "ly": _c(ly), "rx": _c(rx), "ry": _c(ry)}
        if self.safety.estop:
            vals = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
        with self._rc_lock:
            self._rc_sticks = vals
            self._rc_sticks_ts = time.monotonic() if any(abs(v) > 1e-3 for v in vals.values()) else 0.0
        return vals

    def set_rc_raw_keys(self, key_names: Any) -> tuple[list[str], int]:
        cleaned = [str(k).upper() for k in (key_names or []) if str(k).upper() in RC_KEY_BITS]
        if self.safety.estop:
            cleaned = []
        mask = keys_to_mask(cleaned)
        with self._rc_lock:
            self._rc_raw_mask = mask
            self._rc_raw_names = cleaned
            self._rc_raw_ts = time.monotonic() if mask else 0.0
        return cleaned, mask

    # ------------------------------------------------------------------ BrainCo Hands
    def cmd_hand(self, side: Any = "both", preset: Any = None, positions: Any = None, speed: Any = 1.0) -> dict[str, Any]:
        s = str(side or "both").lower()
        if s not in ("left", "right", "both"):
            return {"ok": False, "error": f"Invalid hand side: {side}"}
        try:
            spd = validate_finite_float(speed, "speed", 0.05, 1.0)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}

        if preset:
            spec = BRAINCO_PRESETS.get(str(preset))
            if spec is None:
                return {"ok": False, "error": f"Unknown hand preset: {preset}"}
            label = spec["label"]
            stages = spec.get("stages") or [spec["positions"]]
            stage_delay = float(spec.get("stage_delay", 0.3))
        elif positions is not None:
            if not isinstance(positions, (list, tuple)) or len(positions) != 6:
                return {"ok": False, "error": "positions must be a list of 6 floats in [0.0, 1.0]"}
            try:
                stages = [[validate_finite_float(x, f"pos[{i}]", 0.0, 1.0) for i, x in enumerate(positions)]]
            except ValueError as exc:
                return {"ok": False, "error": str(exc)}
            label = "Custom"
            stage_delay = 0.0
        else:
            return {"ok": False, "error": "Provide either 'preset' or 'positions'"}

        if self.dry_run:
            self.events.add(f"[DRY-RUN] Suppressed BrainCo hands ({s}): {label} @ speed {spd:.1f}", "warn", "dry_run")
            with self._lock:
                self._state_dirty = True
            return {"ok": True, "dry_run": True, "side": s, "label": label, "positions": stages[-1], "speed": round(spd, 2)}

        sides = ["left", "right"] if s == "both" else [s]
        with self._lock:
            tokens = {}
            for hs in sides:
                self._hand_seq[hs] += 1
                tokens[hs] = self._hand_seq[hs]
            self._hand_last_cmd = {
                "side": s,
                "label": label,
                "preset": preset,
                "positions": stages[-1],
                "speed": round(spd, 2),
                "timestamp": time.time(),
            }

        def _worker():
            for idx, st_pos in enumerate(stages):
                for hs in sides:
                    with self._lock:
                        if self._hand_seq[hs] != tokens[hs]:
                            return
                    self.transport.send_hand_positions(hs, st_pos, spd)
                if idx + 1 < len(stages) and stage_delay > 0:
                    time.sleep(stage_delay)

        Thread(target=_worker, daemon=True, name="h2-hand-cmd").start()
        self.events.add(f"BrainCo hands ({s}): {label} @ speed {spd:.1f}", "info", "hands")
        return {"ok": True, "side": s, "label": label, "positions": stages[-1], "speed": round(spd, 2)}

    def cmd_hand_service(self, action: Any) -> dict[str, Any]:
        act = str(action or "").lower()
        if act not in ("start", "stop"):
            return {"ok": False, "error": "action must be 'start' or 'stop'"}
        if self.dry_run:
            self.events.add(f"[DRY-RUN] Suppressed BrainCo hand service action '{act}'", "warn", "dry_run")
            return {"ok": True, "dry_run": True, "action": act}
        return self.transport.manage_hand_service(act)

    # ------------------------------------------------------------------ Payload & SSE Queries
    def subscribe_sse(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=4)
        with self._lock:
            self._sse_clients.append(q)
        return q

    def unsubscribe_sse(self, q: queue.Queue[str]) -> None:
        with self._lock:
            if q in self._sse_clients:
                self._sse_clients.remove(q)

    def _push_sse(self, payload: dict[str, Any]) -> None:
        with self._lock:
            clients = list(self._sse_clients)
        if not clients:
            return
        data = "data: " + json.dumps(payload, separators=(",", ":")) + "\n\n"
        for q in clients:
            try:
                if q.full():
                    q.get_nowait()
                q.put_nowait(data)
            except Exception:
                pass

    def get_catalog_payload(self) -> dict[str, Any]:
        with self._lock:
            dfsm = dict(self._dynamic_fsms)
            darm = list(self._dynamic_arm_actions)
        return export_catalog(dynamic_fsms=dfsm, dynamic_arm_actions=darm)

    def get_status_payload(self) -> dict[str, Any]:
        with self._rc_lock:
            rc_status = {
                "available": True,
                "simulate": self.transport.name == "sim",
                "active_command": dict(self._rc_active_cmd) if self._rc_active_cmd else None,
                "last_command": dict(self._rc_last_cmd) if self._rc_last_cmd else None,
                "sticks": dict(self._rc_sticks),
                "raw_keys": list(self._rc_raw_names),
                "arm_action": self._telemetry.get("arm_action"),
            }
        with self._lock:
            tel = dict(self._telemetry)
            mm = dict(self._motion_mode)
            vui = dict(self._vui_state)
            svcs = list(self._services_list)
            pkg = dict(self._pkg_version) if self._pkg_version else None
            pc2 = dict(self._pc2)
            hand_last = dict(self._hand_last_cmd) if self._hand_last_cmd else None

        hands = tel.get("hands") or {
            "service_running": False,
            "service_binary_exists": False,
            "serial_ports": [],
            "finger_names": BRAINCO_FINGER_NAMES,
            "left": {"connected": False, "positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.0] * 6, "target": [0.0] * 6},
            "right": {"connected": False, "positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.0] * 6, "target": [0.0] * 6},
        }
        if isinstance(hands, dict):
            hands["last_command"] = hand_last

        safety_st = self.safety.status_dict()
        if safety_st["fsm_id"] is not None:
            mm["fsm_id"] = safety_st["fsm_id"]
            mm["fsm_name"] = safety_st["fsm_name"]

        status = {
            "robot_type": "H2",
            "transport": self.transport.name,
            "simulate": bool(tel.get("simulate")),
            "dry_run": self.dry_run,
            "interface": self.interface,
            "dds_connected": bool(tel.get("dds_connected")),
            "dds_hz": float(tel.get("dds_hz", 0.0)),
            "lowstate_age": tel.get("lowstate_age"),
            "lowstate_meta": tel.get("lowstate_meta"),
            "imu_pelvis": tel.get("imu_pelvis"),
            "imu_torso": tel.get("imu_torso"),
            "bms": tel.get("bms"),
            "mainboard": tel.get("mainboard"),
            "odom": tel.get("odom"),
            "motion_mode": mm,
            "pc2": pc2,
            "vui": vui,
            "services": svcs,
            "pkg_version": pkg,
            "remote": rc_status,
            "hands": hands,
            "safety": safety_st,
            "rpc": self.tracker.snapshot(),
            "alerts": {
                "thermal": {
                    "level": self.thermal.level,
                    "hottest_temp": self.thermal.hottest_temp,
                    "hottest_motor": self.thermal.hottest_motor,
                    "fault_ids": sorted(self.thermal.fault_ids),
                },
                "battery": {
                    "level": self.battery.level,
                    "imbalance_warn": self.battery.imbalance_warn,
                },
            },
            "events": self.events.recent(60),
            "timestamp": tel.get("timestamp") or time.time(),
        }
        return {
            "temperatures": tel.get("temperatures", []),
            "positions": tel.get("positions", []),
            "timestamp": status["timestamp"],
            "status": status,
        }
