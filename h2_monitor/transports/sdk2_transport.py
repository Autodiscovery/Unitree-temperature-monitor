"""Unitree SDK2 (CycloneDDS) transport for physical H2 PC2 deployment."""
from __future__ import annotations

import json
import math
import os
import platform
import struct
import subprocess
import time
from threading import Lock
from typing import Any, Callable

from config_h2 import MOTOR_NAMES, MOTOR_TO_MESH, NUM_MOTORS
from ..api_catalog import BRAINCO_FINGER_NAMES, SERVICES
from .base import BaseTransport


def _parse_jpeg_dims(data: bytes) -> tuple[int | None, int | None]:
    for marker in (b"\xff\xc0", b"\xff\xc2"):
        pos = data.find(marker)
        if pos != -1 and pos + 9 <= len(data):
            try:
                h, w = struct.unpack(">HH", data[pos + 5 : pos + 9])
                if 0 < w < 10000 and 0 < h < 10000:
                    return w, h
            except struct.error:
                pass
    return None, None


class CameraManager:
    """On-demand JPEG camera streamer backed by Unitree SDK2 VideoClient."""

    def __init__(self):
        self._rpc_lock = Lock()
        self._state_lock = Lock()
        self._client = None
        self._client_failed_at = 0.0
        self._latest_jpeg: bytes | None = None
        self._latest_ts = 0.0
        self._width: int | None = None
        self._height: int | None = None
        self._size_kb = 0.0
        self._fps = 0.0
        self._last_error: str | None = None
        self._active_viewers = 0

    def _ensure_client(self):
        if self._client is not None:
            return self._client
        if time.monotonic() - self._client_failed_at < 3.0:
            return None
        try:
            from unitree_sdk2py.go2.video.video_client import VideoClient

            vc = VideoClient()
            vc.SetTimeout(2.0)
            vc.Init()
            self._client = vc
            self._last_error = None
            return vc
        except Exception as exc:
            self._client_failed_at = time.monotonic()
            self._last_error = str(exc)
            return None

    def fetch_frame(self, max_age: float = 0.04) -> bytes | None:
        now = time.monotonic()
        with self._state_lock:
            if self._latest_jpeg is not None and (now - self._latest_ts) < max_age:
                return self._latest_jpeg
        with self._rpc_lock:
            now = time.monotonic()
            with self._state_lock:
                if self._latest_jpeg is not None and (now - self._latest_ts) < max_age:
                    return self._latest_jpeg
            vc = self._ensure_client()
            if vc is None:
                return None
            try:
                code, raw = vc.GetImageSample()
            except Exception as exc:
                with self._state_lock:
                    self._last_error = f"VideoClient error: {exc}"
                return None
            if code != 0 or not raw:
                with self._state_lock:
                    self._last_error = f"VideoClient returned code {code}"
                return None
            buf = bytes(raw)
            if not buf.startswith(b"\xff\xd8"):
                with self._state_lock:
                    self._last_error = "Invalid JPEG header from videohub"
                return None
            eoi = buf.rfind(b"\xff\xd9")
            if eoi != -1:
                buf = buf[: eoi + 2]
            t_done = time.monotonic()
            with self._state_lock:
                if self._latest_ts > 0:
                    dt = t_done - self._latest_ts
                    if dt > 0:
                        inst = 1.0 / dt
                        self._fps = round(0.7 * self._fps + 0.3 * inst, 1) if self._fps else round(inst, 1)
                if self._width is None:
                    self._width, self._height = _parse_jpeg_dims(buf)
                self._latest_jpeg = buf
                self._latest_ts = t_done
                self._size_kb = round(len(buf) / 1024.0, 1)
                self._last_error = None
            return buf

    def stream_generator(self, target_fps: float = 15.0):
        target_fps = max(1.0, min(25.0, float(target_fps)))
        interval = 1.0 / target_fps
        with self._state_lock:
            self._active_viewers += 1
        try:
            while True:
                t0 = time.monotonic()
                frame = self.fetch_frame(max_age=interval * 0.75)
                if frame is not None:
                    yield (
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(frame)).encode("ascii")
                        + b"\r\n\r\n"
                        + frame
                        + b"\r\n"
                    )
                else:
                    time.sleep(0.35)
                    continue
                sleep_for = interval - (time.monotonic() - t0)
                if sleep_for > 0:
                    time.sleep(sleep_for)
        finally:
            with self._state_lock:
                self._active_viewers = max(0, self._active_viewers - 1)
                if self._active_viewers == 0:
                    self._fps = 0.0

    def get_info(self) -> dict[str, Any]:
        with self._state_lock:
            return {
                "available": self._latest_jpeg is not None or self._last_error is None,
                "simulate": False,
                "width": self._width,
                "height": self._height,
                "fps": self._fps,
                "size_kb": self._size_kb,
                "active_viewers": self._active_viewers,
                "error": self._last_error,
            }


class Sdk2Transport(BaseTransport):
    """Live CycloneDDS transport using unitree_sdk2py for Unitree H2 PC2."""

    name = "sdk2"

    def __init__(
        self,
        interface: str = "eth0",
        domain_id: int = 0,
        on_telemetry: Callable[[dict[str, Any]], None] | None = None,
        on_api_response: Callable[[str, int, int, str], None] | None = None,
        on_log: Callable[[str, str, str], None] | None = None,
    ):
        super().__init__(on_telemetry=on_telemetry, on_api_response=on_api_response, on_log=on_log)
        self.interface = interface
        self.domain_id = int(domain_id)
        self._lock = Lock()
        self._subscribers: list[Any] = []
        self._api_pubs: dict[str, Any] = {}
        self._req_ctor = None
        self._rc_pub = None
        self._wc_ctor = None
        self._hand_pubs: dict[str, Any] = {"left": None, "right": None}
        self._motor_cmds_cls = None
        self._motor_cmd_ctor = None
        self._service_dir = os.environ.get("BRAINCO_SERVICE_DIR", "/home/unitree/brainco_hand_service")
        self._hand_proc = None
        self.camera = CameraManager()

        self._last_lowstate_ts = 0.0
        self._msg_count = 0
        self._rate_ts = time.monotonic()
        self._hz = 0.0
        self._state: dict[str, Any] = {
            "temperatures": [],
            "positions": [],
            "imu_pelvis": None,
            "imu_torso": None,
            "bms": None,
            "mainboard": None,
            "odom": None,
            "vui": {"volume": None, "led_rgb": None, "asr_log": []},
            "arm_action": None,
            "hands": {
                "service_running": False,
                "service_binary_exists": os.path.isfile(os.path.join(self._service_dir, "bin", "brainco_hand_server")),
                "serial_ports": [],
                "finger_names": BRAINCO_FINGER_NAMES,
                "left": {"connected": False, "positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.0] * 6, "target": [0.0] * 6},
                "right": {"connected": False, "positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.0] * 6, "target": [0.0] * 6},
            },
        }

    def start(self) -> None:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import (
            unitree_api_msg_dds__Request_,
            unitree_go_msg_dds__MotorCmd_,
            unitree_go_msg_dds__WirelessController_,
        )
        from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
        from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_ as ApiRequest_, Response_ as ApiResponse_
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import (
            MotorCmds_,
            MotorStates_,
            SportModeState_,
            WirelessController_,
        )
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import (
            BmsState_ as HgBmsState,
            IMUState_ as HgIMUState,
            LowState_ as HgLowState,
            MainBoardState_ as HgMainBoardState,
        )

        if self.interface:
            ChannelFactoryInitialize(self.domain_id, self.interface)
        else:
            ChannelFactoryInitialize(self.domain_id)

        self._req_ctor = unitree_api_msg_dds__Request_
        self._wc_ctor = unitree_go_msg_dds__WirelessController_
        self._motor_cmds_cls = MotorCmds_
        self._motor_cmd_ctor = unitree_go_msg_dds__MotorCmd_

        # API request publishers + response subscribers for all 5 H2 services
        for svc, meta in SERVICES.items():
            pub = ChannelPublisher(meta["dds_req"], ApiRequest_)
            pub.Init()
            self._api_pubs[svc] = pub
            sub = ChannelSubscriber(meta["dds_resp"], ApiResponse_)
            sub.Init(lambda msg, s=svc: self._on_api_resp(s, msg), 20)
            self._subscribers.append(sub)

        # Telemetry subscriptions
        low_sub = ChannelSubscriber("rt/lowstate", HgLowState)
        low_sub.Init(self._on_lowstate, 10)
        self._subscribers.append(low_sub)

        bms_sub = ChannelSubscriber("rt/lf/bmsstate", HgBmsState)
        bms_sub.Init(self._on_bms, 10)
        self._subscribers.append(bms_sub)

        mb_sub = ChannelSubscriber("rt/lf/mainboardstate", HgMainBoardState)
        mb_sub.Init(self._on_mainboard, 10)
        self._subscribers.append(mb_sub)

        imu_sub = ChannelSubscriber("rt/lf/secondary_imu", HgIMUState)
        imu_sub.Init(self._on_torso_imu, 10)
        self._subscribers.append(imu_sub)

        odom_sub = ChannelSubscriber("rt/lf/odommodestate", SportModeState_)
        odom_sub.Init(self._on_odom, 10)
        self._subscribers.append(odom_sub)

        arm_sub = ChannelSubscriber("rt/arm/action/state", String_)
        arm_sub.Init(self._on_arm_state, 10)
        self._subscribers.append(arm_sub)

        asr_sub = ChannelSubscriber("rt/audio_msg", String_)
        asr_sub.Init(self._on_asr_msg, 10)
        self._subscribers.append(asr_sub)

        rc_pub = ChannelPublisher("rt/wirelesscontroller", WirelessController_)
        rc_pub.Init()
        self._rc_pub = rc_pub

        for side in ("left", "right"):
            hp = ChannelPublisher(f"rt/brainco/{side}/cmd", MotorCmds_)
            hp.Init()
            self._hand_pubs[side] = hp
            hs = ChannelSubscriber(f"rt/brainco/{side}/state", MotorStates_)
            hs.Init(lambda m, s=side: self._on_hand_state(s, m), 10)
            self._subscribers.append(hs)

        self.log(f"SDK2 CycloneDDS transport active on {self.interface}", "info")

    def stop(self) -> None:
        self.manage_hand_service("stop")

    def _on_api_resp(self, service: str, msg: Any) -> None:
        if self.on_api_response:
            self.on_api_response(
                service,
                int(msg.header.identity.id),
                int(msg.header.status.code),
                str(getattr(msg, "data", "")),
            )

    def _on_lowstate(self, msg: Any) -> None:
        now = time.time()
        self._msg_count += 1
        self._last_lowstate_ts = now
        mono = time.monotonic()
        dt = mono - self._rate_ts
        if dt >= 1.0:
            self._hz = round(self._msg_count / dt, 1)
            self._msg_count = 0
            self._rate_ts = mono

        temps, positions = [], []
        limit = min(NUM_MOTORS, len(msg.motor_state))
        for i in range(limit):
            m = msg.motor_state[i]
            t = getattr(m, "temperature", [0, 0])
            t0 = int(t[0]) if hasattr(t, "__len__") and len(t) >= 1 else int(t)
            t1 = int(t[1]) if hasattr(t, "__len__") and len(t) >= 2 else t0
            mstate = int(getattr(m, "motorstate", 0))
            q_val = round(float(m.q), 5)
            temps.append({
                "motor_id": i,
                "motor_name": MOTOR_NAMES.get(i, f"Motor {i}"),
                "mesh_name": MOTOR_TO_MESH.get(i, ""),
                "surface": t0,
                "winding": t1,
                "temp1": t0,
                "temp2": t1,
                "avg": round((t0 + t1) / 2.0, 1),
                "position": q_val,
                "velocity": round(float(m.dq), 4),
                "torque": round(float(m.tau_est), 3),
                "voltage": round(float(getattr(m, "vol", 0.0)), 1),
                "mode": int(getattr(m, "mode", 0)),
                "motorstate": mstate,
                "motorstate_hex": f"0x{mstate:08X}" if mstate else "0x0",
            })
            positions.append({"motor_id": i, "position": q_val, "link_name": MOTOR_TO_MESH.get(i)})

        imu = getattr(msg, "imu_state", None)
        pelvis = None
        if imu is not None:
            pelvis = {
                "rpy": [round(float(x), 4) for x in imu.rpy],
                "rpy_deg": [round(math.degrees(float(x)), 1) for x in imu.rpy],
                "quaternion": [round(float(x), 4) for x in imu.quaternion],
                "gyroscope": [round(float(x), 3) for x in imu.gyroscope],
                "accelerometer": [round(float(x), 3) for x in imu.accelerometer],
                "temperature": int(imu.temperature),
            }
        with self._lock:
            self._state["temperatures"] = temps
            self._state["positions"] = positions
            self._state["imu_pelvis"] = pelvis
            self._state["lowstate_meta"] = {
                "mode_pr": int(getattr(msg, "mode_pr", 0)),
                "mode_machine": int(getattr(msg, "mode_machine", 0)),
                "tick": int(getattr(msg, "tick", 0)),
                "version": [int(x) for x in getattr(msg, "version", [0, 0])],
            }
            snap = dict(self._state)
            snap["dds_connected"] = True
            snap["dds_hz"] = self._hz
            snap["lowstate_age"] = 0.0
            snap["simulate"] = False
        if self.on_telemetry:
            self.on_telemetry(snap)

    def _on_bms(self, msg: Any) -> None:
        raw_v = [int(v) for v in msg.bmsvoltage]
        pack_v = round((raw_v[0] if raw_v and raw_v[0] > 0 else max(raw_v or [0])) / 1000.0, 2)
        cur_a = round(int(msg.current) / 1000.0, 2)
        cells = [int(c) for c in msg.cell_vol if int(c) > 0]
        temps = [int(t) for t in msg.temperature if int(t) != 0]
        with self._lock:
            self._state["bms"] = {
                "soc": int(msg.soc),
                "soh": int(msg.soh),
                "voltage_v": pack_v,
                "current_a": cur_a,
                "power_w": round(pack_v * cur_a, 1),
                "cycle": int(msg.cycle),
                "temperatures": temps,
                "temp_max": max(temps) if temps else None,
                "cell_count": len(cells),
                "cell_min_mv": min(cells) if cells else 0,
                "cell_max_mv": max(cells) if cells else 0,
                "cell_delta_mv": (max(cells) - min(cells)) if cells else 0,
                "cells_mv": cells,
            }

    def _on_mainboard(self, msg: Any) -> None:
        temps = [int(t) for t in msg.temperature if int(t) != 0]
        with self._lock:
            self._state["mainboard"] = {
                "temperatures": temps,
                "temp_max": max(temps) if temps else None,
                "fan_state": [int(f) for f in msg.fan_state],
                "state": [int(s) for s in msg.state],
            }

    def _on_torso_imu(self, msg: Any) -> None:
        with self._lock:
            self._state["imu_torso"] = {
                "rpy": [round(float(x), 4) for x in msg.rpy],
                "rpy_deg": [round(math.degrees(float(x)), 1) for x in msg.rpy],
                "quaternion": [round(float(x), 4) for x in msg.quaternion],
                "gyroscope": [round(float(x), 3) for x in msg.gyroscope],
                "accelerometer": [round(float(x), 3) for x in msg.accelerometer],
                "temperature": int(msg.temperature),
            }

    def _on_odom(self, msg: Any) -> None:
        with self._lock:
            self._state["odom"] = {
                "x": round(float(msg.position[0]), 3),
                "y": round(float(msg.position[1]), 3),
                "z": round(float(msg.position[2]), 3),
                "yaw": round(float(msg.imu_state.rpy[2]), 3),
                "vx": round(float(msg.velocity[0]), 3),
                "vy": round(float(msg.velocity[1]), 3),
                "omega": round(float(msg.yaw_speed), 3),
            }

    def _on_arm_state(self, msg: Any) -> None:
        try:
            parsed = json.loads(msg.data) if msg.data else None
        except Exception:
            parsed = {"raw": str(msg.data)}
        with self._lock:
            self._state["arm_action"] = parsed

    def _on_asr_msg(self, msg: Any) -> None:
        try:
            parsed = json.loads(msg.data) if msg.data else {}
        except Exception:
            parsed = {"text": str(msg.data)}
        with self._lock:
            log = list(self._state["vui"].get("asr_log", []))
            log.append(parsed)
            self._state["vui"]["asr_log"] = log[-20:]

    def _on_hand_state(self, side: str, msg: Any) -> None:
        if not hasattr(msg, "states") or len(msg.states) < 6:
            return
        with self._lock:
            h = self._state["hands"][side]
            h["connected"] = True
            h["positions"] = [round(float(msg.states[i].q), 3) for i in range(6)]
            h["speeds"] = [round(float(msg.states[i].dq), 3) for i in range(6)]
            h["currents"] = [round(float(msg.states[i].tau_est), 3) for i in range(6)]

    def send_api_request(self, service: str, api_id: int, req_id: int, parameter: str = "", noreply: bool = False) -> bool:
        pub = self._api_pubs.get(service)
        if pub is None or self._req_ctor is None:
            return False
        req = self._req_ctor()
        req.header.identity.id = int(req_id)
        req.header.identity.api_id = int(api_id)
        req.header.policy.noreply = bool(noreply)
        req.parameter = str(parameter or "")
        pub.Write(req)
        return True

    def send_rc_frame(self, lx: float, ly: float, rx: float, ry: float, keys: int) -> None:
        if self._rc_pub is None or self._wc_ctor is None:
            return
        msg = self._wc_ctor()
        msg.lx, msg.ly, msg.rx, msg.ry = float(lx), float(ly), float(rx), float(ry)
        msg.keys = int(keys) & 0xFFFF
        self._rc_pub.Write(msg)

    def send_hand_positions(self, side: str, positions: list[float], speed: float) -> bool:
        if self._motor_cmds_cls is None or self._motor_cmd_ctor is None:
            return False
        sides = ["left", "right"] if side == "both" else [side]
        for s in sides:
            pub = self._hand_pubs.get(s)
            if pub is None:
                return False
            cmds = []
            for i in range(6):
                mc = self._motor_cmd_ctor()
                mc.q = float(positions[i])
                mc.dq = float(speed)
                cmds.append(mc)
            msg = self._motor_cmds_cls(cmds=cmds)
            for idx in range(3):
                pub.Write(msg)
                if idx < 2:
                    time.sleep(0.025)
        return True

    def manage_hand_service(self, action: str) -> dict[str, Any]:
        if action == "start":
            bin_path = os.path.join(self._service_dir, "bin", "brainco_hand_server")
            if not os.path.isfile(bin_path):
                return {"ok": False, "error": f"Binary not found: {bin_path}"}
            arch = platform.machine()
            lib_dir = os.path.join(self._service_dir, "lib", arch)
            env = os.environ.copy()
            prev = env.get("LD_LIBRARY_PATH", "")
            env["LD_LIBRARY_PATH"] = f"{lib_dir}:{prev}" if prev else lib_dir
            cmd = [bin_path] + (["-n", self.interface] if self.interface else [])
            proc = subprocess.Popen(cmd, cwd=os.path.join(self._service_dir, "bin"), env=env,
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
            self._hand_proc = proc
            return {"ok": True, "pid": proc.pid, "message": f"Started brainco_hand_server (PID {proc.pid})"}
        if action == "stop":
            if self._hand_proc is not None and self._hand_proc.poll() is None:
                self._hand_proc.terminate()
            return {"ok": True, "stopped": True}
        return {"ok": False, "error": f"Unknown action: {action}"}

    def get_camera_frame(self, max_age: float = 0.04) -> bytes | None:
        return self.camera.fetch_frame(max_age=max_age)

    def get_camera_info(self) -> dict[str, Any]:
        return self.camera.get_info()

    def stream_camera(self, target_fps: float = 15.0):
        return self.camera.stream_generator(target_fps=target_fps)

    def get_topics(self, touch_active: bool = False) -> dict[str, Any]:
        hz = self._hz
        ref = [
            {"topic": "rt/lowstate", "type": "unitree_hg/LowState_", "role": "31-DoF motors + Pelvis IMU", "min_hz": 100, "hz": hz, "status": "ok" if hz > 50 else "warn"},
            {"topic": "rt/lf/bmsstate", "type": "unitree_hg/BmsState_", "role": "18S BMS pack & cells", "min_hz": 1, "hz": 5.0 if self._state.get("bms") else 0.0, "status": "ok" if self._state.get("bms") else "warn"},
            {"topic": "rt/lf/mainboardstate", "type": "unitree_hg/MainBoardState_", "role": "Mainboard temps & fans", "min_hz": 1, "hz": 1.0 if self._state.get("mainboard") else 0.0, "status": "ok" if self._state.get("mainboard") else "warn"},
            {"topic": "rt/lf/secondary_imu", "type": "unitree_hg/IMUState_", "role": "Torso IMU", "min_hz": 5, "hz": 20.0 if self._state.get("imu_torso") else 0.0, "status": "ok" if self._state.get("imu_torso") else "warn"},
            {"topic": "rt/lf/odommodestate", "type": "unitree_go/SportModeState_", "role": "H2 odometry & velocity", "min_hz": 5, "hz": 20.0 if self._state.get("odom") else 0.0, "status": "ok" if self._state.get("odom") else "warn"},
        ]
        for meta in SERVICES.values():
            ref.append({"topic": meta["dds_req"], "type": "unitree_api/Request_", "role": f"{meta['label']} RPC", "min_hz": 0, "hz": 0.0, "status": "ok"})
        return {"reference": ref, "active": ref if touch_active else [], "transport": "sdk2"}
