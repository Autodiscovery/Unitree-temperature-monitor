"""ROS 2 transport supporting official unitree_api topics and JSON mock fallback.

Includes ActiveTopicScanner (adapted from A2-W topic_scan.py) that measures live
rates of every published ROS 2 topic ONLY while the Topics tab is open and drops
all temporary raw subscriptions within 6 s after it closes.
"""
from __future__ import annotations

import io
import json
import math
import os
import time
from threading import Event, Lock, Thread
from typing import Any, Callable


def sanitize_cyclonedds_uri() -> str | None:
    """Clear CYCLONEDDS_URI if it points to a nonexistent file:// XML path.

    Prevents rmw_cyclonedds_cpp domain-creation failures when a parent shell
    exports a stale CycloneDDS XML path from another workspace.
    """
    uri = os.environ.get("CYCLONEDDS_URI", "").strip()
    if uri.startswith("file://"):
        path = uri[7:]
        if not os.path.isfile(path):
            os.environ.pop("CYCLONEDDS_URI", None)
            return f"Cleared missing CYCLONEDDS_URI file path: {path}"
    return None

from config_h2 import MOTOR_NAMES, MOTOR_TO_MESH, NUM_MOTORS
from ..api_catalog import SERVICES
from .base import BaseTransport

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs.msg import CompressedImage as RosCompressedImage, Image as RosImage
    from std_msgs.msg import String as RosString
except ImportError:  # pragma: no cover
    rclpy = None
    SingleThreadedExecutor = None
    Node = object
    qos_profile_sensor_data = None
    get_message = None
    RosCompressedImage = None
    RosImage = None
    RosString = None

try:
    from unitree_api.msg import Request as UnitreeRequest, Response as UnitreeResponse
except ImportError:  # pragma: no cover
    UnitreeRequest = UnitreeResponse = None

try:
    from unitree_hg.msg import BmsState as HgBmsState, IMUState as HgIMUState, LowState as HgLowState, MainBoardState as HgMainBoardState
except ImportError:  # pragma: no cover
    HgBmsState = HgIMUState = HgLowState = HgMainBoardState = None

try:
    from unitree_go.msg import MotorCmd, MotorCmds, MotorStates, SportModeState, WirelessController
except ImportError:  # pragma: no cover
    MotorCmd = MotorCmds = MotorStates = SportModeState = WirelessController = None


INTERNAL_TOPICS = {"/rosout", "/parameter_events"}


class ActiveTopicScanner:
    """On-demand ROS 2 topic rate scanner (pure-Python logic testable with FakeNode)."""

    IDLE_AFTER = 6.0

    def __init__(self, node: Any):
        self.node = node
        self.last_request = -1e9
        self.subs: dict[str, dict[str, Any]] = {}
        self.last_t = time.monotonic()

    def touch(self, now: float | None = None) -> None:
        self.last_request = time.monotonic() if now is None else now

    def drop_all(self) -> None:
        for entry in list(self.subs.values()):
            try:
                self.node.destroy_subscription(entry["sub"])
            except Exception:
                pass
        self.subs.clear()

    def tick(self, now: float | None = None) -> list[dict[str, Any]] | None:
        now = time.monotonic() if now is None else now
        if (now - self.last_request) > self.IDLE_AFTER:
            if self.subs:
                self.drop_all()
            return None

        dt = max(1e-3, now - self.last_t)
        self.last_t = now

        try:
            graph = self.node.get_topic_names_and_types()
        except Exception:
            return []

        seen: set[str] = set()
        rows: list[dict[str, Any]] = []
        for topic, types in graph:
            if topic in INTERNAL_TOPICS or not types:
                continue
            try:
                pubs = self.node.count_publishers(topic)
            except Exception:
                pubs = 0
            if pubs <= 0:
                continue
            seen.add(topic)
            type_str = types[0]
            if topic not in self.subs and get_message is not None:
                try:
                    msg_cls = get_message(type_str)
                    entry = {"type": type_str, "count": 0, "bytes": 0, "sub": None}

                    def _make_cb(ent):
                        def _cb(raw_msg):
                            ent["count"] += 1
                            try:
                                ent["bytes"] += len(raw_msg)
                            except TypeError:
                                pass
                        return _cb

                    entry["sub"] = self.node.create_subscription(
                        msg_cls, topic, _make_cb(entry), qos_profile_sensor_data, raw=True
                    )
                    self.subs[topic] = entry
                except Exception:
                    continue

            ent = self.subs.get(topic)
            if ent is not None:
                hz = round(ent["count"] / dt, 1)
                kbps = round(ent["bytes"] / dt / 1024.0, 1)
                ent["count"] = 0
                ent["bytes"] = 0
                rows.append({"topic": topic, "type": type_str, "pubs": pubs, "hz": hz, "kbps": kbps})

        for stale in list(self.subs.keys() - seen):
            try:
                self.node.destroy_subscription(self.subs[stale]["sub"])
            except Exception:
                pass
            del self.subs[stale]

        rows.sort(key=lambda r: r["topic"])
        return rows


class Ros2Transport(BaseTransport):
    """Connects the H2 dashboard to ROS 2 topics (/api/<svc>/* and telemetry)."""

    name = "ros2"

    def __init__(
        self,
        domain_id: int = 0,
        on_telemetry: Callable[[dict[str, Any]], None] | None = None,
        on_api_response: Callable[[str, int, int, str], None] | None = None,
        on_log: Callable[[str, str, str], None] | None = None,
    ):
        super().__init__(on_telemetry=on_telemetry, on_api_response=on_api_response, on_log=on_log)
        self.domain_id = int(domain_id)
        self._node: Any = None
        self._exec: Any = None
        self._owns_rclpy = False
        self._stop_ev = Event()
        self._spin_thread: Thread | None = None
        self._lock = Lock()
        self._scanner: ActiveTopicScanner | None = None
        self._cached_active_topics: list[dict[str, Any]] = []
        self._pubs_api: dict[str, Any] = {}
        self._pubs_json_api: dict[str, Any] = {}
        self._pub_rc: Any = None
        self._pubs_hand: dict[str, Any] = {}
        self._topic_counts: dict[str, int] = {}
        self._last_lowstate_ts = 0.0
        self._msg_count = 0
        self._rate_ts = time.monotonic()
        self._hz = 0.0
        self._cam_lock = Lock()
        self._cam_jpeg: bytes | None = None
        self._cam_ts = 0.0
        self._cam_comp_ts = 0.0
        self._cam_w: int | None = None
        self._cam_h: int | None = None
        self._cam_fps = 0.0
        self._state: dict[str, Any] = {
            "temperatures": [],
            "positions": [],
            "imu_pelvis": None,
            "imu_torso": None,
            "bms": None,
            "mainboard": None,
            "odom": None,
            "vui": {"volume": None, "led_rgb": None, "asr_log": []},
            "hands": {
                "service_running": False,
                "service_binary_exists": False,
                "serial_ports": [],
                "finger_names": ["Thumb", "Thumb Aux", "Index", "Middle", "Ring", "Pinky"],
                "left": {"connected": False, "positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.0] * 6, "target": [0.0] * 6},
                "right": {"connected": False, "positions": [0.0] * 6, "speeds": [0.0] * 6, "currents": [0.0] * 6, "target": [0.0] * 6},
            },
        }

    def start(self) -> None:
        if rclpy is None:
            raise RuntimeError("rclpy is not available; source ROS 2 or use --transport sim/sdk2")
        warn = sanitize_cyclonedds_uri()
        if warn:
            self.log(warn, "warn")
        if not rclpy.ok():
            rclpy.init(domain_id=self.domain_id)
            self._owns_rclpy = True

        node = rclpy.create_node("h2_status_dashboard")
        self._node = node
        self._scanner = ActiveTopicScanner(node)

        # Official unitree_api Request/Response channels + JSON fallback channels for unbuilt workspaces
        for svc, meta in SERVICES.items():
            if UnitreeRequest is not None and UnitreeResponse is not None:
                self._pubs_api[svc] = node.create_publisher(UnitreeRequest, meta["ros_req"], 10)
                node.create_subscription(
                    UnitreeResponse,
                    meta["ros_resp"],
                    lambda msg, s=svc: self._on_unitree_resp(s, msg),
                    20,
                )
            if RosString is not None:
                self._pubs_json_api[svc] = node.create_publisher(RosString, f"/h2_sim{meta['ros_req']}", 10)
                node.create_subscription(
                    RosString,
                    f"/h2_sim{meta['ros_resp']}",
                    lambda msg, s=svc: self._on_json_resp(s, msg),
                    20,
                )

        if RosString is not None:
            node.create_subscription(RosString, "/h2_sim/telemetry", self._on_json_telemetry, 10)
            node.create_subscription(RosString, "/audio_msg", self._on_audio_msg, 10)
        if RosCompressedImage is not None:
            node.create_subscription(
                RosCompressedImage, "/camera/image_raw/compressed", self._on_compressed_image, qos_profile_sensor_data
            )
        if RosImage is not None:
            node.create_subscription(RosImage, "/camera/image_raw", self._on_raw_image, qos_profile_sensor_data)
            node.create_subscription(RosImage, "/camera/color/image_raw", self._on_raw_image, qos_profile_sensor_data)
        if HgLowState is not None:
            node.create_subscription(HgLowState, "/lowstate", self._on_lowstate, qos_profile_sensor_data)
            node.create_subscription(HgLowState, "/lf/lowstate", self._on_lowstate, qos_profile_sensor_data)
        if HgBmsState is not None:
            node.create_subscription(HgBmsState, "/lf/bmsstate", self._on_bms, qos_profile_sensor_data)
        if HgMainBoardState is not None:
            node.create_subscription(HgMainBoardState, "/lf/mainboardstate", self._on_mainboard, qos_profile_sensor_data)
        if HgIMUState is not None:
            node.create_subscription(HgIMUState, "/lf/secondary_imu", self._on_torso_imu, qos_profile_sensor_data)
        if SportModeState is not None:
            node.create_subscription(SportModeState, "/lf/odommodestate", self._on_odom, qos_profile_sensor_data)
        if WirelessController is not None:
            self._pub_rc = node.create_publisher(WirelessController, "/wirelesscontroller", 10)
        if MotorCmds is not None:
            for side in ("left", "right"):
                self._pubs_hand[side] = node.create_publisher(MotorCmds, f"/brainco/{side}/cmd", 10)
                if MotorStates is not None:
                    node.create_subscription(
                        MotorStates, f"/brainco/{side}/state", lambda m, s=side: self._on_hand_state(s, m), 10
                    )

        node.create_timer(1.0, self._scan_timer)
        self._exec = SingleThreadedExecutor()
        self._exec.add_node(node)
        self._stop_ev.clear()
        self._spin_thread = Thread(target=self._spin_loop, daemon=True, name="h2-ros2-spin")
        self._spin_thread.start()
        mode_note = "unitree_api + JSON sim fallback" if UnitreeRequest is not None else "JSON /h2_sim/api/* (unitree_api not built)"
        self.log(f"ROS 2 transport active ({mode_note})", "info")

    def stop(self) -> None:
        self._stop_ev.set()
        if self._scanner is not None:
            self._scanner.drop_all()
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=1.5)
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if self._owns_rclpy and rclpy is not None and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

    def _spin_loop(self) -> None:
        while not self._stop_ev.is_set() and rclpy.ok():
            try:
                self._exec.spin_once(timeout_sec=0.05)
            except Exception:
                time.sleep(0.05)

    def _scan_timer(self) -> None:
        if self._scanner is not None:
            res = self._scanner.tick()
            if res is not None:
                with self._lock:
                    self._cached_active_topics = res

    def _on_unitree_resp(self, service: str, msg: Any) -> None:
        if self.on_api_response:
            self.on_api_response(
                service,
                int(msg.header.identity.id),
                int(msg.header.status.code),
                str(getattr(msg, "data", "")),
            )

    def _on_json_resp(self, service: str, msg: Any) -> None:
        try:
            d = json.loads(msg.data)
            if self.on_api_response:
                self.on_api_response(service, int(d["id"]), int(d.get("code", 0)), str(d.get("data", "")))
        except Exception:
            pass

    def _emit_snapshot(self) -> None:
        now = time.time()
        mono = time.monotonic()
        dt = mono - self._rate_ts
        if dt >= 1.0:
            self._hz = round(self._msg_count / dt, 1)
            self._msg_count = 0
            self._rate_ts = mono
        with self._lock:
            snap = dict(self._state)
            snap["dds_connected"] = (now - self._last_lowstate_ts) < 2.5 if self._last_lowstate_ts > 0 else False
            snap["dds_hz"] = self._hz
            snap["lowstate_age"] = round(now - self._last_lowstate_ts, 2) if self._last_lowstate_ts > 0 else None
            snap["simulate"] = False
        if self.on_telemetry:
            self.on_telemetry(snap)

    def _on_json_telemetry(self, msg: Any) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        self._msg_count += 1
        self._last_lowstate_ts = time.time()
        with self._lock:
            self._state.update(d)
        self._emit_snapshot()

    def _on_lowstate(self, msg: Any) -> None:
        self._msg_count += 1
        self._last_lowstate_ts = time.time()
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
        imu = msg.imu_state
        with self._lock:
            self._state["temperatures"] = temps
            self._state["positions"] = positions
            self._state["imu_pelvis"] = {
                "rpy": [round(float(x), 4) for x in imu.rpy],
                "rpy_deg": [round(math.degrees(float(x)), 1) for x in imu.rpy],
                "quaternion": [round(float(x), 4) for x in imu.quaternion],
                "gyroscope": [round(float(x), 3) for x in imu.gyroscope],
                "accelerometer": [round(float(x), 3) for x in imu.accelerometer],
                "temperature": int(imu.temperature),
            }
        self._emit_snapshot()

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

    def _on_audio_msg(self, msg: Any) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            d = {"text": str(msg.data)}
        with self._lock:
            log = list(self._state["vui"].get("asr_log", []))
            log.append(d)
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
        sent = False
        pub = self._pubs_api.get(service)
        if pub is not None and UnitreeRequest is not None:
            req = UnitreeRequest()
            req.header.identity.id = int(req_id)
            req.header.identity.api_id = int(api_id)
            req.header.policy.noreply = bool(noreply)
            req.parameter = str(parameter or "")
            pub.publish(req)
            sent = True
        jpub = self._pubs_json_api.get(service)
        if jpub is not None and RosString is not None:
            jpub.publish(RosString(data=json.dumps({
                "id": int(req_id),
                "api_id": int(api_id),
                "noreply": bool(noreply),
                "parameter": str(parameter or ""),
            })))
            sent = True
        return sent

    def send_rc_frame(self, lx: float, ly: float, rx: float, ry: float, keys: int) -> None:
        if self._pub_rc is not None and WirelessController is not None:
            m = WirelessController()
            m.lx, m.ly, m.rx, m.ry, m.keys = float(lx), float(ly), float(rx), float(ry), int(keys) & 0xFFFF
            self._pub_rc.publish(m)
        elif "sport" in self._pubs_json_api and RosString is not None:
            self._pubs_json_api["sport"].publish(RosString(data=json.dumps({
                "rc_frame": {"lx": lx, "ly": ly, "rx": rx, "ry": ry, "keys": keys}
            })))

    def trigger_rc_sim_hint(self, cmd_id: str) -> None:
        if "sport" in self._pubs_json_api and RosString is not None:
            self._pubs_json_api["sport"].publish(RosString(data=json.dumps({"rc_cmd": cmd_id})))

    def send_hand_positions(self, side: str, positions: list[float], speed: float) -> bool:
        if not self._pubs_hand or MotorCmds is None or MotorCmd is None:
            return False
        sides = ["left", "right"] if side == "both" else [side]
        for s in sides:
            pub = self._pubs_hand.get(s)
            if pub is None:
                continue
            msg = MotorCmds()
            msg.cmds = [MotorCmd(q=float(positions[i]), dq=float(speed)) for i in range(6)]
            pub.publish(msg)
        return True

    def _on_compressed_image(self, msg: Any) -> None:
        buf = bytes(msg.data)
        if not buf.startswith(b"\xff\xd8"):
            return
        now = time.monotonic()
        with self._cam_lock:
            dt = max(1e-3, now - self._cam_ts) if self._cam_ts else 0.1
            self._cam_fps = round(0.7 * self._cam_fps + 0.3 * (1.0 / dt), 1) if self._cam_ts else 10.0
            self._cam_jpeg = buf
            self._cam_ts = now
            self._cam_comp_ts = now
            self._cam_w = self._cam_w or 640
            self._cam_h = self._cam_h or 480

    def _on_raw_image(self, msg: Any) -> None:
        now = time.monotonic()
        with self._cam_lock:
            if (now - self._cam_comp_ts) < 1.0 or (now - self._cam_ts) < 0.08:
                return
        w, h = int(msg.width), int(msg.height)
        enc = str(getattr(msg, "encoding", "rgb8")).lower()
        raw = bytes(msg.data)
        if w <= 0 or h <= 0 or len(raw) < w * h * 3:
            return
        try:
            from PIL import Image as PilImage
            mode = "BGR" if "bgr" in enc else "RGB"
            im = PilImage.frombytes("RGB", (w, h), raw[: w * h * 3], "raw", mode)
            out = io.BytesIO()
            im.save(out, format="JPEG", quality=80)
            jpeg = out.getvalue()
        except Exception:
            return
        with self._cam_lock:
            dt = max(1e-3, now - self._cam_ts) if self._cam_ts else 0.1
            self._cam_fps = round(0.7 * self._cam_fps + 0.3 * (1.0 / dt), 1) if self._cam_ts else 10.0
            self._cam_jpeg = jpeg
            self._cam_ts = now
            self._cam_w, self._cam_h = w, h

    def get_camera_frame(self, max_age: float = 0.04) -> bytes | None:
        with self._cam_lock:
            if self._cam_jpeg is None or (time.monotonic() - self._cam_ts) > max(1.5, max_age):
                return None
            return self._cam_jpeg

    def get_camera_info(self) -> dict[str, Any]:
        with self._cam_lock:
            avail = self._cam_jpeg is not None and (time.monotonic() - self._cam_ts) < 2.5
            return {
                "available": avail,
                "width": self._cam_w,
                "height": self._cam_h,
                "size_kb": round(len(self._cam_jpeg) / 1024.0, 1) if self._cam_jpeg else 0.0,
                "fps": self._cam_fps,
                "source": "/camera/image_raw",
                "error": None if avail else "Waiting for /camera/image_raw stream...",
            }

    def get_topics(self, touch_active: bool = False) -> dict[str, Any]:
        if touch_active and self._scanner is not None:
            self._scanner.touch()
        with self._lock:
            active = list(self._cached_active_topics)
        ref = []
        for topic, typ, role in (
            ("/camera/image_raw", "sensor_msgs/msg/Image", "H2 Binocular Head Camera (raw)"),
            ("/camera/image_raw/compressed", "sensor_msgs/msg/CompressedImage", "H2 Binocular Head Camera (JPEG)"),
        ):
            ref.append({
                "topic": topic,
                "type": typ,
                "role": role,
                "min_hz": 5,
                "hz": self._cam_fps,
                "status": "ok" if self._cam_jpeg is not None else "idle",
            })
        for svc, meta in SERVICES.items():
            ref.append({
                "topic": meta["ros_req"],
                "type": "unitree_api/msg/Request",
                "role": f"{meta['label']} requests",
                "min_hz": 0,
                "hz": 0.0,
                "status": "ok" if svc in self._pubs_api or svc in self._pubs_json_api else "warn",
            })
        return {"reference": ref, "active": active, "transport": "ros2"}
