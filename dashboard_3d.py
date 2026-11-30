#!/usr/bin/env python3
"""
Unitree H2 EDU (and G1/H1) Web-Based 3D Status Monitor.

Based on Autodiscovery/Unitree-temperature-monitor, extended for Unitree H2 EDU:
- Official H2 31-DoF URDF & STL meshes (unitree_ros/robots/h2_description)
- Live DDS telemetry: LowState (31 motors + Pelvis IMU), BMS, MainBoard, Torso IMU
- Motion mode / FSM status polling (non-blocking)
- PC2 host system health metrics (CPU, RAM, Disk, Thermal, Network)
- Throttled WebSocket streaming (~12 Hz) on configurable port (default 8084)
"""

import argparse
import json
import logging
import math
import os
import platform
import random
import secrets
import signal
import socket
import struct
import subprocess
import sys
import time
from threading import Event, Lock, Thread

from flask import Flask, Response, jsonify, render_template, request, send_from_directory
from flask_socketio import SocketIO

try:
    import psutil
except ImportError:
    psutil = None

# Robot configuration globals (set at runtime)
ROBOT_TYPE = "H2"
MOTOR_NAMES = {}
MOTOR_TO_MESH = {}
MOTOR_GROUPS = []
NUM_MOTORS = 31
URDF_FILENAME = "H2.urdf"
URDF_PATH = "assets/h2"
DEFAULT_PORT = 8084
DEFAULT_HOST = "0.0.0.0"
DEFAULT_INTERFACE = "eth0"
SIMULATE_MODE = False
ACTIVE_INTERFACE = None
ACTIVE_PORT = 8084

LowState_ = None
BmsState_ = None
MainBoardState_ = None
IMUState_ = None

# Keep subscriber references alive for process lifetime
_subscribers = []


def _parse_jpeg_dims(data: bytes):
    """Extract (width, height) from JPEG SOF0/SOF2 marker without external deps."""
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
    """On-demand JPEG camera streamer backed by Unitree SDK2 VideoClient (videohub).

    Fetches frames only when at least one viewer is connected or a snapshot is
    requested, so idle CPU and DDS overhead stay at zero.
    """

    def __init__(self):
        self._rpc_lock = Lock()
        self._state_lock = Lock()
        self._client = None
        self._client_failed_at = 0.0
        self._latest_jpeg = None
        self._latest_ts = 0.0
        self._width = None
        self._height = None
        self._size_kb = 0.0
        self._fps = 0.0
        self._last_error = None
        self._active_viewers = 0

    def _ensure_client(self):
        if SIMULATE_MODE:
            return None
        if self._client is not None:
            return self._client
        # Avoid tight retry loops if videohub is unavailable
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

    def fetch_frame(self, max_age: float = 0.04):
        """Fetch a fresh JPEG frame (or return recent cached frame if fresh enough)."""
        now = time.monotonic()
        with self._state_lock:
            if self._latest_jpeg is not None and (now - self._latest_ts) < max_age:
                return self._latest_jpeg

        with self._rpc_lock:
            # Re-check after acquiring RPC lock in case another viewer just refreshed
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

            # Trim trailing zero-padding bytes after JPEG EOI marker (\xff\xd9)
            eoi = buf.rfind(b"\xff\xd9")
            if eoi != -1:
                buf = buf[: eoi + 2]

            t_done = time.monotonic()
            with self._state_lock:
                if self._latest_ts > 0:
                    dt = t_done - self._latest_ts
                    if dt > 0:
                        inst_fps = 1.0 / dt
                        self._fps = round(0.7 * self._fps + 0.3 * inst_fps, 1) if self._fps else round(inst_fps, 1)
                if self._width is None:
                    self._width, self._height = _parse_jpeg_dims(buf)
                self._latest_jpeg = buf
                self._latest_ts = t_done
                self._size_kb = round(len(buf) / 1024.0, 1)
                self._last_error = None
            return buf

    def stream_generator(self, target_fps: float = 15.0):
        """Yield MJPEG multipart frames while client stays connected."""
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
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        b"Content-Length: " + str(len(frame)).encode("ascii") + b"\r\n\r\n"
                        + frame
                        + b"\r\n"
                    )
                else:
                    time.sleep(0.35)
                    continue

                elapsed = time.monotonic() - t0
                sleep_for = interval - elapsed
                if sleep_for > 0:
                    time.sleep(sleep_for)
        finally:
            with self._state_lock:
                self._active_viewers = max(0, self._active_viewers - 1)
                if self._active_viewers == 0:
                    self._fps = 0.0

    def get_info(self):
        with self._state_lock:
            return {
                "available": not SIMULATE_MODE and (self._latest_jpeg is not None or self._last_error is None),
                "simulate": SIMULATE_MODE,
                "width": self._width,
                "height": self._height,
                "fps": self._fps,
                "size_kb": self._size_kb,
                "active_viewers": self._active_viewers,
                "error": self._last_error,
            }


camera_manager = CameraManager()

# ---------------------------------------------------------------------------
# Unitree H2 Virtual RC Controller (rt/wirelesscontroller + optional SDK RPC)
# ---------------------------------------------------------------------------
RC_KEY_BITS = {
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

# Exact mapping of Unitree H2 RC Controller reference card
RC_COMMANDS = {
    # Mode (H2)
    "zero_moment": {
        "label": "Zero Moment",
        "combo": "L2 + Y",
        "keys": ["L2", "Y"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "zero_torque",
        "confirm": True,
        "note": "Drops all motor torque immediately.",
    },
    "damping": {
        "label": "① Damping",
        "combo": "L2 + B",
        "keys": ["L2", "B"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "damp",
        "priority": "estop",
        "note": "Enters safe passive damping mode.",
    },
    "damping_protect": {
        "label": "① Damping Protection (5s)",
        "combo": "L2 + B (5s)",
        "keys": ["L2", "B"],
        "mode": "long_5s",
        "category": "mode",
        "priority": "estop",
        "note": "In motion control mode, long-press ① for 5s to enter damping protection.",
    },
    "locked_standing": {
        "label": "② Locked Standing",
        "combo": "L2 + Up",
        "keys": ["L2", "UP"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "stand_up",
        "note": "Requires manual assistance when hanging.",
    },
    "lie_stand": {
        "label": "③ Lie <-> Stand",
        "combo": "L2 + X",
        "keys": ["L2", "X"],
        "mode": "short",
        "category": "mode",
        "note": "Toggle between lying down and standing.",
    },
    # Box Out / In (④)
    "box_out": {
        "label": "④ Box Out",
        "combo": "L1 + Up (2s)",
        "keys": ["L1", "UP"],
        "mode": "long_2s",
        "category": "box",
        "note": "Hold 2s to start Box Out sequence.",
    },
    "box_in": {
        "label": "④ Box In",
        "combo": "L1 + Down (2s)",
        "keys": ["L1", "DOWN"],
        "mode": "long_2s",
        "category": "box",
        "note": "Hold 2s to start Box In sequence.",
    },
    "box_prev": {
        "label": "④ Step Previous",
        "combo": "2× START",
        "keys": ["START"],
        "mode": "double_click",
        "category": "box",
        "note": "Box Out/In previous step (steps 2 & 3).",
    },
    "box_next": {
        "label": "④ Step Next",
        "combo": "2× SELECT",
        "keys": ["SELECT"],
        "mode": "double_click",
        "category": "box",
        "note": "Box Out/In next step (steps 2 & 3).",
    },
    # Motion Control Switching (▲ 2s long press)
    "running_mode": {
        "label": "⑤ Running Mode",
        "combo": "R2 + A (2s)",
        "keys": ["R2", "A"],
        "mode": "long_2s",
        "category": "motion",
        "note": "Hold 2s. Requires manual assistance to stand upright.",
    },
    "regular_mode": {
        "label": "⑥ Regular Mode",
        "combo": "R1 + Y (2s)",
        "keys": ["R1", "Y"],
        "mode": "long_2s",
        "category": "motion",
        "note": "Hold 2s. Standard walking & interactive motions.",
    },
    "dance_mode": {
        "label": "⑦ Dance Mode",
        "combo": "R1 + B (2s)",
        "keys": ["R1", "B"],
        "mode": "long_2s",
        "category": "motion",
        "note": "Hold 2s. Required before Dance 1–4 movements.",
    },
    # Dance Movements (★ single short press, performed in Dance Mode)
    "dance_1": {
        "label": "Dance 1 (↓ 0.6m)",
        "combo": "R1 + Up",
        "keys": ["R1", "UP"],
        "mode": "short",
        "category": "dance",
        "note": "Clearance: ↓ 0.6m. Requires Dance Mode.",
    },
    "dance_2": {
        "label": "Dance 2 (←0.6m, ↑1m)",
        "combo": "R1 + Down",
        "keys": ["R1", "DOWN"],
        "mode": "short",
        "category": "dance",
        "note": "Clearance: ←0.6m, ↑1m. Requires Dance Mode.",
    },
    "dance_3": {
        "label": "Dance 3 (→1.6m, ↓0.6m)",
        "combo": "R1 + Left",
        "keys": ["R1", "LEFT"],
        "mode": "short",
        "category": "dance",
        "note": "Clearance: →1.6m, ↓0.6m. Requires Dance Mode.",
    },
    "dance_4": {
        "label": "Dance 4 (↑0.5m, ↓1.2m, →1.8m)",
        "combo": "R1 + Right",
        "keys": ["R1", "RIGHT"],
        "mode": "short",
        "category": "dance",
        "note": "Clearance: ↑0.5m, ↓1.2m, →1.8m. Requires Dance Mode.",
    },
    "dance_estop": {
        "label": "Dance E-Stop",
        "combo": "2× START",
        "keys": ["START"],
        "mode": "double_click",
        "category": "dance",
        "priority": "estop",
        "note": "Emergency-stop motion during dance.",
    },
    # Interactional (★ single short press, performed in Regular Mode)
    "handshake": {
        "label": "Handshake",
        "combo": "SELECT + A",
        "keys": ["SELECT", "A"],
        "mode": "short",
        "category": "interactional",
        "arm_action_id": 27,
    },
    "wave_hand": {
        "label": "Wave Hand",
        "combo": "SELECT + Y",
        "keys": ["SELECT", "Y"],
        "mode": "short",
        "category": "interactional",
        "arm_action_id": 26,
    },
    "reject": {
        "label": "Reject",
        "combo": "SELECT + X",
        "keys": ["SELECT", "X"],
        "mode": "short",
        "category": "interactional",
        "arm_action_id": 22,
    },
    "face_wave": {
        "label": "Face Wave",
        "combo": "2× Y",
        "keys": ["Y"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 25,
    },
    "right_kiss": {
        "label": "Right Kiss",
        "combo": "2× X",
        "keys": ["X"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 13,
    },
    "clap": {
        "label": "Clap",
        "combo": "2× A",
        "keys": ["A"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 17,
    },
    "right_raise": {
        "label": "Right Raise",
        "combo": "2× B",
        "keys": ["B"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 23,
    },
    "flex_left": {
        "label": "Flex Left",
        "combo": "2× Left",
        "keys": ["LEFT"],
        "mode": "double_click",
        "category": "interactional",
    },
    "flex_right": {
        "label": "Flex Right",
        "combo": "2× Right",
        "keys": ["RIGHT"],
        "mode": "double_click",
        "category": "interactional",
    },
    "release": {
        "label": "Release / Stop Interactive",
        "combo": "2× Down",
        "keys": ["DOWN"],
        "mode": "double_click",
        "category": "interactional",
        "arm_action_id": 99,
        "priority": "estop",
    },
    "stepping_standing": {
        "label": "Stepping / Standing",
        "combo": "START",
        "keys": ["START"],
        "mode": "short",
        "category": "interactional",
    },
}


def _keys_to_mask(key_names):
    mask = 0
    for k in key_names:
        bit = RC_KEY_BITS.get(str(k).upper(), 0)
        mask |= bit
    return mask & 0xFFFF


class RemoteControlManager:
    """Publishes virtual Unitree RC packets on rt/wirelesscontroller at 50 Hz
    and supports optional direct SDK RPCs (LocoClient / G1ArmActionClient).

    When idle (no active button sequence, no raw key held, sticks zeroed),
    no DDS packets are transmitted so the physical RC controller and Unitree
    app are never interfered with.
    """

    def __init__(self):
        self._lock = Lock()
        self._pub = None
        self._wc_ctor = None
        self._loco_client = None
        self._arm_client = None
        self._seq_cancel = Event()
        self._seq_id = 0

        # Active state
        self._sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
        self._sticks_updated_at = 0.0
        self._raw_keys = 0
        self._raw_key_names = []
        self._raw_keys_updated_at = 0.0
        self._seq_keys = 0
        self._active_command = None
        self._last_command = None
        self._arm_action_state = None
        self._loop_started = False

    def init_dds(self):
        """Initialize rt/wirelesscontroller publisher and rt/arm/action/state subscriber."""
        if SIMULATE_MODE:
            return
        try:
            from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
            from unitree_sdk2py.idl.default import unitree_go_msg_dds__WirelessController_
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_

            pub = ChannelPublisher("rt/wirelesscontroller", WirelessController_)
            pub.Init()
            self._pub = pub
            self._wc_ctor = unitree_go_msg_dds__WirelessController_
            print("  Publisher : rt/wirelesscontroller")

            def _on_arm_state(msg):
                try:
                    parsed = json.loads(msg.data) if msg.data else None
                except Exception:
                    parsed = {"raw": str(msg.data)}
                with self._lock:
                    self._arm_action_state = parsed

            arm_sub = ChannelSubscriber("rt/arm/action/state", String_)
            arm_sub.Init(_on_arm_state, 10)
            _subscribers.append(arm_sub)
            print("  Subscribed: rt/arm/action/state")
        except Exception as exc:
            print(f"[RemoteControl] DDS init warning: {exc}")

    def start(self):
        with self._lock:
            if self._loop_started:
                return
            self._loop_started = True
        Thread(target=self._tx_loop, daemon=True, name="rc-tx-loop").start()

    def _ensure_loco_client(self):
        if SIMULATE_MODE:
            return None
        if self._loco_client is not None:
            return self._loco_client
        try:
            from unitree_sdk2py.h2.loco.h2_loco_client import LocoClient

            c = LocoClient()
            c.SetTimeout(2.5)
            c.Init()
            self._loco_client = c
            return c
        except Exception as exc:
            print(f"[RemoteControl] LocoClient init warning: {exc}")
            return None

    def _ensure_arm_client(self):
        if SIMULATE_MODE:
            return None
        if self._arm_client is not None:
            return self._arm_client
        try:
            from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient

            c = G1ArmActionClient()
            c.SetTimeout(2.5)
            c.Init()
            self._arm_client = c
            return c
        except Exception as exc:
            print(f"[RemoteControl] G1ArmActionClient init warning: {exc}")
            return None

    def _write_frame(self, lx: float, ly: float, rx: float, ry: float, keys: int):
        if SIMULATE_MODE or self._pub is None or self._wc_ctor is None:
            return
        try:
            msg = self._wc_ctor()
            msg.lx = float(lx)
            msg.ly = float(ly)
            msg.rx = float(rx)
            msg.ry = float(ry)
            msg.keys = int(keys) & 0xFFFF
            self._pub.Write(msg)
        except Exception as exc:
            print(f"[RemoteControl] publish error: {exc}")

    def _tx_loop(self):
        """50 Hz transmitter active only while sticks or keys are non-zero,
        sending a short burst of zero frames on release before going idle."""
        period = 0.02  # 50 Hz
        tail_zero_frames = 0

        while True:
            mono = time.monotonic()
            with self._lock:
                # Dead-man timeout for virtual sticks (0.6s without refresh -> zero)
                if self._sticks_updated_at > 0 and (mono - self._sticks_updated_at) > 0.6:
                    self._sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
                    self._sticks_updated_at = 0.0

                # Safety timeout for raw held keys (6.0s max continuous hold without refresh)
                if self._raw_keys != 0 and self._raw_keys_updated_at > 0 and (mono - self._raw_keys_updated_at) > 6.0:
                    self._raw_keys = 0
                    self._raw_key_names = []
                    self._raw_keys_updated_at = 0.0

                lx = self._sticks["lx"]
                ly = self._sticks["ly"]
                rx = self._sticks["rx"]
                ry = self._sticks["ry"]
                keys = (self._seq_keys | self._raw_keys) & 0xFFFF

            active = (keys != 0) or (abs(lx) > 1e-3) or (abs(ly) > 1e-3) or (abs(rx) > 1e-3) or (abs(ry) > 1e-3)
            if active:
                self._write_frame(lx, ly, rx, ry, keys)
                tail_zero_frames = 8  # Send 8 zero frames (~160 ms) after release
            elif tail_zero_frames > 0:
                self._write_frame(0.0, 0.0, 0.0, 0.0, 0)
                tail_zero_frames -= 1

            time.sleep(period)

    def set_sticks(self, lx: float, ly: float, rx: float, ry: float):
        def _clamp(v):
            try:
                f = float(v)
            except (TypeError, ValueError):
                return 0.0
            if math.isnan(f) or math.isinf(f):
                return 0.0
            return max(-1.0, min(1.0, f))

        clx, cly, crx, cry = _clamp(lx), _clamp(ly), _clamp(rx), _clamp(ry)
        with self._lock:
            self._sticks = {"lx": clx, "ly": cly, "rx": crx, "ry": cry}
            if any(abs(v) > 1e-3 for v in (clx, cly, crx, cry)):
                self._sticks_updated_at = time.monotonic()
            else:
                self._sticks_updated_at = 0.0

    def zero_sticks(self):
        with self._lock:
            self._sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
            self._sticks_updated_at = 0.0

    def set_raw_keys(self, key_names):
        cleaned = [str(k).upper() for k in (key_names or []) if str(k).upper() in RC_KEY_BITS]
        mask = _keys_to_mask(cleaned)
        with self._lock:
            self._raw_keys = mask
            self._raw_key_names = cleaned
            self._raw_keys_updated_at = time.monotonic() if mask != 0 else 0.0
        return cleaned, mask

    def cancel_active(self):
        with self._lock:
            self._seq_id += 1
            self._seq_cancel.set()
            self._seq_keys = 0
            self._active_command = None
        return True

    def trigger_estop(self):
        """Immediately cancel holds, zero sticks, send L2+B on RC, and call LocoClient.Damp()."""
        self.zero_sticks()
        self.set_raw_keys([])
        result = self.trigger_command("damping", transport="rc")
        if not SIMULATE_MODE:
            def _rpc_damp():
                loco = self._ensure_loco_client()
                if loco is not None:
                    try:
                        loco.Damp()
                    except Exception as exc:
                        print(f"[RemoteControl] RPC Damp warning: {exc}")

            Thread(target=_rpc_damp, daemon=True).start()
        return result

    def trigger_command(self, cmd_id: str, transport: str = "rc"):
        spec = RC_COMMANDS.get(cmd_id)
        if spec is None:
            return {"ok": False, "error": f"Unknown RC command: {cmd_id}"}

        # Optional direct SDK RPC transport for supported commands
        if transport == "sdk":
            if "arm_action_id" in spec:
                action_id = spec["arm_action_id"]
                if SIMULATE_MODE:
                    with self._lock:
                        self._last_command = {
                            "id": cmd_id,
                            "label": spec["label"],
                            "combo": f"SDK Arm #{action_id}",
                            "transport": "sdk",
                            "status": "ok (simulated)",
                            "timestamp": time.time(),
                        }
                    return {"ok": True, "command": cmd_id, "transport": "sdk", "simulated": True}
                arm = self._ensure_arm_client()
                if arm is None:
                    return {"ok": False, "error": "G1ArmActionClient unavailable"}
                try:
                    code = arm.ExecuteAction(action_id)
                except Exception as exc:
                    return {"ok": False, "error": f"ArmAction RPC error: {exc}"}
                with self._lock:
                    self._last_command = {
                        "id": cmd_id,
                        "label": spec["label"],
                        "combo": f"SDK Arm #{action_id}",
                        "transport": "sdk",
                        "status": "ok" if code == 0 else f"code {code}",
                        "timestamp": time.time(),
                    }
                return {"ok": code == 0, "command": cmd_id, "transport": "sdk", "code": code}

            if "loco_rpc" in spec:
                rpc_name = spec["loco_rpc"]
                if SIMULATE_MODE:
                    with self._lock:
                        self._last_command = {
                            "id": cmd_id,
                            "label": spec["label"],
                            "combo": f"SDK Loco.{rpc_name}()",
                            "transport": "sdk",
                            "status": "ok (simulated)",
                            "timestamp": time.time(),
                        }
                    return {"ok": True, "command": cmd_id, "transport": "sdk", "simulated": True}
                loco = self._ensure_loco_client()
                if loco is None:
                    return {"ok": False, "error": "LocoClient unavailable"}
                try:
                    if rpc_name == "damp":
                        code = loco.SetFsmId(1)
                    elif rpc_name == "zero_torque":
                        code = loco.SetFsmId(0)
                    elif rpc_name == "stand_up":
                        code = loco.SetFsmId(4)
                    else:
                        code = -1
                except Exception as exc:
                    return {"ok": False, "error": f"LocoClient RPC error: {exc}"}
                with self._lock:
                    self._last_command = {
                        "id": cmd_id,
                        "label": spec["label"],
                        "combo": f"SDK Loco.{rpc_name}()",
                        "transport": "sdk",
                        "status": "ok" if code == 0 else f"code {code}",
                        "timestamp": time.time(),
                    }
                return {"ok": code == 0, "command": cmd_id, "transport": "sdk", "code": code}

        # Virtual RC sequence over rt/wirelesscontroller
        keys = spec["keys"]
        mode = spec["mode"]

        # Build (mask, duration_sec) stages
        stages = []
        if mode == "double_click":
            m = _keys_to_mask(keys)
            # Two clicks with 200ms rising-edge spacing (Unitree double-click window is 300ms)
            stages = [(m, 0.10), (0, 0.10), (m, 0.10), (0, 0.14)]
        else:
            hold_sec = 0.26
            if mode == "long_2s":
                hold_sec = 2.30
            elif mode == "long_5s":
                hold_sec = 5.30
            if len(keys) >= 2:
                # Lead with modifier(s) slightly before action key so rising-edge combo checks fire cleanly
                mod_mask = _keys_to_mask(keys[:-1])
                full_mask = _keys_to_mask(keys)
                stages = [(mod_mask, 0.08), (full_mask, hold_sec), (0, 0.14)]
            else:
                full_mask = _keys_to_mask(keys)
                stages = [(full_mask, hold_sec), (0, 0.14)]

        total_dur = sum(d for _, d in stages)

        with self._lock:
            self._seq_id += 1
            my_seq_id = self._seq_id
            self._seq_cancel.set()
            cancel_ev = Event()
            self._seq_cancel = cancel_ev
            self._active_command = {
                "id": cmd_id,
                "label": spec["label"],
                "combo": spec["combo"],
                "mode": mode,
                "duration": round(total_dur, 2),
                "elapsed": 0.0,
                "progress": 0.0,
                "started_at": time.time(),
            }

        def _runner():
            t_start = time.monotonic()
            cancelled = False
            try:
                for mask, dur in stages:
                    stage_end = time.monotonic() + dur
                    with self._lock:
                        if self._seq_id != my_seq_id:
                            cancelled = True
                            break
                        self._seq_keys = mask
                    while time.monotonic() < stage_end:
                        if cancel_ev.is_set():
                            cancelled = True
                            break
                        elapsed = time.monotonic() - t_start
                        with self._lock:
                            if self._seq_id == my_seq_id and self._active_command is not None:
                                self._active_command["elapsed"] = round(elapsed, 2)
                                self._active_command["progress"] = round(min(1.0, elapsed / total_dur), 3)
                        time.sleep(0.02)
                    if cancelled:
                        break
            finally:
                with self._lock:
                    if self._seq_id == my_seq_id:
                        self._seq_keys = 0
                        self._active_command = None
                        self._last_command = {
                            "id": cmd_id,
                            "label": spec["label"],
                            "combo": spec["combo"],
                            "transport": "rc (sim)" if SIMULATE_MODE else "rc",
                            "status": "cancelled" if cancelled else "sent",
                            "timestamp": time.time(),
                        }

        Thread(target=_runner, daemon=True, name=f"rc-cmd-{cmd_id}").start()
        return {
            "ok": True,
            "command": cmd_id,
            "label": spec["label"],
            "combo": spec["combo"],
            "mode": mode,
            "duration": round(total_dur, 2),
            "transport": "rc (sim)" if SIMULATE_MODE else "rc",
        }

    def get_status(self):
        with self._lock:
            return {
                "available": True,
                "simulate": SIMULATE_MODE,
                "dds_publisher_ready": self._pub is not None,
                "active_command": dict(self._active_command) if self._active_command else None,
                "last_command": dict(self._last_command) if self._last_command else None,
                "sticks": dict(self._sticks),
                "raw_keys": list(self._raw_key_names),
                "arm_action": dict(self._arm_action_state) if isinstance(self._arm_action_state, dict) else self._arm_action_state,
            }


# ---------------------------------------------------------------------------
# BrainCo Revo2 Dexterous Hands (rt/brainco/{left,right}/{cmd,state})
# ---------------------------------------------------------------------------
BRAINCO_FINGER_NAMES = ["Thumb", "Thumb Aux", "Index", "Middle", "Ring", "Pinky"]

BRAINCO_PRESETS = {
    "open": {
        "label": "Open",
        "positions": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    },
    "relaxed": {
        "label": "Relaxed",
        "positions": [0.25, 0.35, 0.30, 0.35, 0.40, 0.45],
    },
    "fist": {
        "label": "Fist",
        "positions": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        # Two-stage wrap so thumb closes outside fingers (matches test_brainco_hand_server)
        "stages": [
            [0.0, 0.90, 1.0, 1.0, 1.0, 1.0],
            [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        ],
        "stage_delay": 0.32,
    },
    "pinch": {
        "label": "Pinch",
        "positions": [0.65, 0.85, 0.72, 0.0, 0.0, 0.0],
    },
    "point": {
        "label": "Point",
        "positions": [0.75, 0.85, 0.0, 1.0, 1.0, 1.0],
    },
    "peace": {
        "label": "Peace (V)",
        "positions": [0.75, 0.85, 0.0, 0.0, 1.0, 1.0],
    },
    "thumbs_up": {
        "label": "Thumbs Up",
        "positions": [0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
    },
    "ok": {
        "label": "OK Sign",
        "positions": [0.62, 0.85, 0.68, 0.0, 0.0, 0.0],
    },
    "grip": {
        "label": "Handshake Grip",
        "positions": [0.40, 0.60, 0.55, 0.60, 0.65, 0.65],
    },
}


class BrainCoHandManager:
    """DDS client and optional local process launcher for BrainCo Revo2 hands
    backed by /home/unitree/brainco_hand_service."""

    def __init__(self):
        self._lock = Lock()
        self._service_dir = os.environ.get("BRAINCO_SERVICE_DIR", "/home/unitree/brainco_hand_service")
        self._proc = None
        self._pubs = {"left": None, "right": None}
        self._motor_cmds_cls = None
        self._motor_cmd_ctor = None
        self._hands = {
            "left": {
                "positions": [0.0] * 6,
                "speeds": [0.0] * 6,
                "currents": [0.0] * 6,
                "target": [0.0] * 6,
                "last_state_ts": 0.0,
            },
            "right": {
                "positions": [0.0] * 6,
                "speeds": [0.0] * 6,
                "currents": [0.0] * 6,
                "target": [0.0] * 6,
                "last_state_ts": 0.0,
            },
        }
        self._last_cmd = None
        self._last_error = None
        self._seq_id = {"left": 0, "right": 0}
        self._cached_srv_running = False
        self._cached_serial_ports = []
        self._cached_probe_ts = 0.0

    def init_dds(self):
        """Initialize rt/brainco/{left,right}/{cmd,state} DDS channels."""
        if SIMULATE_MODE:
            return
        try:
            from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
            from unitree_sdk2py.idl.default import unitree_go_msg_dds__MotorCmd_
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_

            self._motor_cmds_cls = MotorCmds_
            self._motor_cmd_ctor = unitree_go_msg_dds__MotorCmd_

            for side in ("left", "right"):
                pub = ChannelPublisher(f"rt/brainco/{side}/cmd", MotorCmds_)
                pub.Init()
                self._pubs[side] = pub
                print(f"  Publisher : rt/brainco/{side}/cmd")

                def _make_cb(hand_side):
                    def _cb(msg):
                        if not hasattr(msg, "states") or len(msg.states) < 6:
                            return
                        now = time.time()
                        pos = [round(float(msg.states[i].q), 3) for i in range(6)]
                        vel = [round(float(msg.states[i].dq), 3) for i in range(6)]
                        cur = [round(float(msg.states[i].tau_est), 3) for i in range(6)]
                        with self._lock:
                            h = self._hands[hand_side]
                            h["positions"] = pos
                            h["speeds"] = vel
                            h["currents"] = cur
                            h["last_state_ts"] = now
                    return _cb

                sub = ChannelSubscriber(f"rt/brainco/{side}/state", MotorStates_)
                sub.Init(_make_cb(side), 10)
                _subscribers.append(sub)
                print(f"  Subscribed: rt/brainco/{side}/state")
        except Exception as exc:
            print(f"[BrainCoHands] DDS init warning: {exc}")

    def _detect_serial_ports(self):
        ports = []
        try:
            for name in sorted(os.listdir("/dev")):
                if name.startswith(("ttyUN", "ttyHAND", "ttyUSB")):
                    ports.append(f"/dev/{name}")
        except Exception:
            pass
        return ports

    def _is_server_process_running(self):
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return True
        try:
            res = subprocess.run(
                ["pgrep", "-f", "brainco_hand_server"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=1.0,
            )
            return res.returncode == 0
        except Exception:
            return False

    def start_service(self):
        if SIMULATE_MODE:
            return {"ok": True, "message": "Simulated BrainCo hands already active"}
        if self._is_server_process_running():
            return {"ok": True, "message": "brainco_hand_server is already running"}

        bin_path = os.path.join(self._service_dir, "bin", "brainco_hand_server")
        if not os.path.isfile(bin_path):
            return {"ok": False, "error": f"Binary not found: {bin_path}"}

        arch = platform.machine()
        lib_dir = os.path.join(self._service_dir, "lib", arch)
        env = os.environ.copy()
        prev_ld = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = f"{lib_dir}:{prev_ld}" if prev_ld else lib_dir

        cmd = [bin_path]
        if ACTIVE_INTERFACE:
            cmd.extend(["-n", ACTIVE_INTERFACE])

        try:
            proc = subprocess.Popen(
                cmd,
                cwd=os.path.join(self._service_dir, "bin"),
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            with self._lock:
                self._proc = proc
                self._last_error = None
            return {"ok": True, "pid": proc.pid, "message": f"Started brainco_hand_server (PID {proc.pid})"}
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            return {"ok": False, "error": f"Failed to start brainco_hand_server: {exc}"}

    def stop_service(self):
        if SIMULATE_MODE:
            return {"ok": True, "message": "Simulation mode"}
        stopped = False
        with self._lock:
            proc = self._proc
            self._proc = None
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2.0)
                stopped = True
            except Exception:
                try:
                    proc.kill()
                    stopped = True
                except Exception:
                    pass
        if not stopped:
            try:
                res = subprocess.run(["pkill", "-INT", "-f", "brainco_hand_server"], timeout=2.0)
                stopped = res.returncode == 0
            except Exception:
                pass
        return {"ok": True, "stopped": stopped}

    def _publish_single(self, side: str, positions, speed: float):
        clamped = [max(0.0, min(1.0, float(p))) for p in positions[:6]]
        while len(clamped) < 6:
            clamped.append(0.0)
        spd = max(0.05, min(1.0, float(speed)))

        with self._lock:
            self._hands[side]["target"] = [round(x, 3) for x in clamped]
            if SIMULATE_MODE:
                self._hands[side]["positions"] = [round(x, 3) for x in clamped]
                self._hands[side]["speeds"] = [round(spd, 2)] * 6
                self._hands[side]["currents"] = [round(0.08 + 0.12 * x, 3) for x in clamped]
                self._hands[side]["last_state_ts"] = time.time()
                return True

        pub = self._pubs.get(side)
        if pub is None or self._motor_cmds_cls is None or self._motor_cmd_ctor is None:
            return False

        cmds = []
        for i in range(6):
            mc = self._motor_cmd_ctor()
            mc.q = float(clamped[i])
            mc.dq = float(spd)
            cmds.append(mc)
        msg = self._motor_cmds_cls(cmds=cmds)
        # Publish 3 frames spaced 25ms apart for reliable volatile DDS delivery
        for idx in range(3):
            pub.Write(msg)
            if idx < 2:
                time.sleep(0.025)
        return True

    def send_command(self, side: str = "both", preset: str = None, positions=None, speed: float = 1.0):
        side = str(side or "both").lower()
        if side not in ("left", "right", "both"):
            return {"ok": False, "error": f"Invalid hand side: {side}"}
        sides = ["left", "right"] if side == "both" else [side]

        stages = None
        stage_delay = 0.0
        label = "Custom"

        if preset:
            spec = BRAINCO_PRESETS.get(preset)
            if spec is None:
                return {"ok": False, "error": f"Unknown hand preset: {preset}"}
            label = spec["label"]
            if "stages" in spec:
                stages = spec["stages"]
                stage_delay = float(spec.get("stage_delay", 0.3))
            else:
                stages = [spec["positions"]]
        elif positions is not None:
            if not isinstance(positions, (list, tuple)) or len(positions) != 6:
                return {"ok": False, "error": "positions must be a list of 6 floats in [0.0, 1.0]"}
            stages = [[float(x) for x in positions]]
        else:
            return {"ok": False, "error": "Provide either 'preset' or 'positions'"}

        try:
            spd = max(0.05, min(1.0, float(speed)))
        except (TypeError, ValueError):
            spd = 1.0

        seq_tokens = {}
        with self._lock:
            for s in sides:
                self._seq_id[s] += 1
                seq_tokens[s] = self._seq_id[s]
            self._last_cmd = {
                "side": side,
                "label": label,
                "preset": preset,
                "positions": [round(max(0.0, min(1.0, float(x))), 3) for x in stages[-1]],
                "speed": round(spd, 2),
                "timestamp": time.time(),
            }

        def _worker():
            for idx, stage_pos in enumerate(stages):
                for s in sides:
                    with self._lock:
                        if self._seq_id[s] != seq_tokens[s]:
                            return
                    self._publish_single(s, stage_pos, spd)
                if idx + 1 < len(stages) and stage_delay > 0:
                    time.sleep(stage_delay)

        Thread(target=_worker, daemon=True, name="brainco-hand-cmd").start()
        return {
            "ok": True,
            "side": side,
            "label": label,
            "positions": stages[-1],
            "speed": round(spd, 2),
        }

    def get_status(self, force_probe: bool = False):
        now = time.time()
        mono = time.monotonic()
        if force_probe or (mono - self._cached_probe_ts) >= 2.5:
            self._cached_serial_ports = self._detect_serial_ports()
            self._cached_srv_running = True if SIMULATE_MODE else self._is_server_process_running()
            self._cached_probe_ts = mono
        serial_ports = list(self._cached_serial_ports)
        srv_running = self._cached_srv_running
        with self._lock:
            hands_out = {}
            for side in ("left", "right"):
                h = self._hands[side]
                age = round(now - h["last_state_ts"], 2) if h["last_state_ts"] > 0 else None
                connected = True if SIMULATE_MODE else (age is not None and age < 2.5)
                hands_out[side] = {
                    "connected": connected,
                    "age": age,
                    "positions": list(h["positions"]),
                    "speeds": list(h["speeds"]),
                    "currents": list(h["currents"]),
                    "target": list(h["target"]),
                }
            return {
                "service_running": srv_running,
                "service_binary_exists": os.path.isfile(os.path.join(self._service_dir, "bin", "brainco_hand_server")),
                "serial_ports": serial_ports,
                "finger_names": BRAINCO_FINGER_NAMES,
                "left": hands_out["left"],
                "right": hands_out["right"],
                "last_command": dict(self._last_cmd) if self._last_cmd else None,
                "error": self._last_error,
            }


remote_manager = RemoteControlManager()
hand_manager = BrainCoHandManager()

app = Flask(__name__)
app.config["SECRET_KEY"] = os.getenv("FLASK_SECRET_KEY", secrets.token_hex(16))
app.config["TEMPLATES_AUTO_RELOAD"] = True
socketio = SocketIO(
    app,
    cors_allowed_origins="*",
    async_mode="threading",
    logger=False,
    engineio_logger=False,
)

# Suppress noisy routine request logs
logging.getLogger("werkzeug").setLevel(logging.ERROR)

data_lock = Lock()

# Latest motor telemetry (backwards-compatible with original /api/motors & motor_update)
motor_data = {
    "temperatures": [],
    "positions": [],
    "timestamp": 0.0,
}

# Full H2 robot + PC2 host status snapshot
robot_status = {
    "robot_type": "H2",
    "simulate": False,
    "interface": None,
    "dds_connected": False,
    "dds_hz": 0.0,
    "lowstate_age": None,
    "lowstate_meta": {
        "mode_pr": None,
        "mode_machine": None,
        "tick": 0,
        "version": [0, 0],
    },
    "imu_pelvis": None,
    "imu_torso": None,
    "bms": None,
    "mainboard": None,
    "motion_mode": {
        "name": None,
        "form": None,
        "fsm_id": None,
        "fsm_name": None,
        "source": "pending",
    },
    "pc2": None,
    "timestamp": 0.0,
}

# DDS message rate tracking
_lowstate_msg_count = 0
_last_lowstate_ts = 0.0
_last_rate_ts = time.monotonic()
_current_dds_hz = 0.0
_state_dirty = False


def load_robot_config(robot_type: str, simulate: bool = False):
    """Load configuration and DDS message types for the selected robot."""
    global ROBOT_TYPE, MOTOR_NAMES, MOTOR_TO_MESH, MOTOR_GROUPS, NUM_MOTORS
    global URDF_FILENAME, URDF_PATH, DEFAULT_PORT, DEFAULT_HOST, DEFAULT_INTERFACE
    global LowState_, BmsState_, MainBoardState_, IMUState_

    ROBOT_TYPE = robot_type.upper()

    if ROBOT_TYPE == "H2":
        from config_h2 import (
            DEFAULT_HOST as H2_HOST,
            DEFAULT_INTERFACE as H2_IFACE,
            DEFAULT_PORT as H2_PORT,
            MOTOR_GROUPS as H2_GROUPS,
            MOTOR_NAMES as H2_NAMES,
            MOTOR_TO_MESH as H2_MESH,
            NUM_MOTORS as H2_NUM,
            URDF_FILENAME as H2_URDF,
            URDF_PATH as H2_URDF_PATH,
        )

        MOTOR_NAMES = H2_NAMES
        MOTOR_TO_MESH = H2_MESH
        MOTOR_GROUPS = H2_GROUPS
        NUM_MOTORS = H2_NUM
        URDF_FILENAME = H2_URDF
        URDF_PATH = H2_URDF_PATH
        DEFAULT_PORT = H2_PORT
        DEFAULT_HOST = H2_HOST
        DEFAULT_INTERFACE = H2_IFACE

        if not simulate:
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import (
                BmsState_ as HG_BmsState,
                IMUState_ as HG_IMUState,
                LowState_ as HG_LowState,
                MainBoardState_ as HG_MainBoardState,
            )

            LowState_ = HG_LowState
            BmsState_ = HG_BmsState
            MainBoardState_ = HG_MainBoardState
            IMUState_ = HG_IMUState

    elif ROBOT_TYPE == "G1":
        from config_g1 import (
            DEFAULT_HOST as G1_HOST,
            DEFAULT_PORT as G1_PORT,
            MOTOR_NAMES as G1_NAMES,
            MOTOR_TO_MESH as G1_MESH,
            URDF_FILENAME as G1_URDF,
            URDF_PATH as G1_URDF_PATH,
        )

        MOTOR_NAMES = G1_NAMES
        MOTOR_TO_MESH = G1_MESH
        MOTOR_GROUPS = []
        NUM_MOTORS = 29
        URDF_FILENAME = G1_URDF
        URDF_PATH = G1_URDF_PATH
        DEFAULT_PORT = G1_PORT
        DEFAULT_HOST = G1_HOST
        DEFAULT_INTERFACE = "eth0"

        if not simulate:
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_ as G1_LowState

            LowState_ = G1_LowState

    elif ROBOT_TYPE == "H1":
        from config_h1 import (
            DEFAULT_HOST as H1_HOST,
            DEFAULT_PORT as H1_PORT,
            MOTOR_NAMES as H1_NAMES,
            MOTOR_TO_MESH as H1_MESH,
            URDF_FILENAME as H1_URDF,
            URDF_PATH as H1_URDF_PATH,
        )

        MOTOR_NAMES = H1_NAMES
        MOTOR_TO_MESH = H1_MESH
        MOTOR_GROUPS = []
        NUM_MOTORS = len(H1_NAMES)
        URDF_FILENAME = H1_URDF
        URDF_PATH = H1_URDF_PATH
        DEFAULT_PORT = H1_PORT
        DEFAULT_HOST = H1_HOST
        DEFAULT_INTERFACE = "eth0"

        if not simulate:
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_ as H1_LowState

            LowState_ = H1_LowState

    else:
        raise ValueError(f"Unknown robot type: {robot_type}. Must be 'h2', 'g1', or 'h1'")

    with data_lock:
        robot_status["robot_type"] = ROBOT_TYPE
        robot_status["simulate"] = simulate


def _extract_imu(imu_msg):
    """Extract serializable IMU dictionary from unitree_hg IMUState_."""
    if imu_msg is None:
        return None
    rpy = [round(float(x), 4) for x in imu_msg.rpy]
    rpy_deg = [round(math.degrees(float(x)), 1) for x in imu_msg.rpy]
    return {
        "rpy": rpy,
        "rpy_deg": rpy_deg,
        "quaternion": [round(float(x), 4) for x in imu_msg.quaternion],
        "gyroscope": [round(float(x), 3) for x in imu_msg.gyroscope],
        "accelerometer": [round(float(x), 3) for x in imu_msg.accelerometer],
        "temperature": int(imu_msg.temperature),
    }


def low_state_callback(msg):
    """Process incoming rt/lowstate DDS frames (typically 500 Hz on H2)."""
    global _lowstate_msg_count, _last_lowstate_ts, _state_dirty

    now = time.time()
    _lowstate_msg_count += 1
    _last_lowstate_ts = now

    if not hasattr(msg, "motor_state") or len(msg.motor_state) == 0:
        return

    temps = []
    positions = []
    limit = min(NUM_MOTORS, len(msg.motor_state))

    for i in range(limit):
        motor = msg.motor_state[i]
        motor_info = {
            "motor_id": i,
            "motor_name": MOTOR_NAMES.get(i, f"Motor {i}"),
            "mesh_name": MOTOR_TO_MESH.get(i, ""),
        }

        if hasattr(motor, "temperature"):
            temp = motor.temperature
            try:
                if hasattr(temp, "__len__") and len(temp) >= 2:
                    t0, t1 = int(temp[0]), int(temp[1])
                    motor_info["surface"] = t0
                    motor_info["winding"] = t1
                    motor_info["temp1"] = t0
                    motor_info["temp2"] = t1
                    motor_info["avg"] = round((t0 + t1) / 2.0, 1)
                elif hasattr(temp, "__len__") and len(temp) == 1:
                    t0 = int(temp[0])
                    motor_info["surface"] = t0
                    motor_info["winding"] = t0
                    motor_info["temp1"] = t0
                    motor_info["temp2"] = t0
                    motor_info["avg"] = float(t0)
                else:
                    t0 = int(temp)
                    motor_info["surface"] = t0
                    motor_info["winding"] = t0
                    motor_info["temp1"] = t0
                    motor_info["temp2"] = t0
                    motor_info["avg"] = float(t0)
            except (TypeError, AttributeError):
                t0 = int(temp)
                motor_info["surface"] = t0
                motor_info["winding"] = t0
                motor_info["temp1"] = t0
                motor_info["temp2"] = t0
                motor_info["avg"] = float(t0)

        if hasattr(motor, "q"):
            q_val = float(motor.q)
            motor_info["position"] = round(q_val, 5)
            positions.append(
                {
                    "motor_id": i,
                    "position": round(q_val, 5),
                    "link_name": MOTOR_TO_MESH.get(i, None),
                }
            )

        if hasattr(motor, "dq"):
            motor_info["velocity"] = round(float(motor.dq), 4)
        if hasattr(motor, "tau_est"):
            motor_info["torque"] = round(float(motor.tau_est), 3)
        if hasattr(motor, "vol"):
            motor_info["voltage"] = round(float(motor.vol), 1)
        if hasattr(motor, "mode"):
            motor_info["mode"] = int(motor.mode)
        if hasattr(motor, "motorstate"):
            mstate = int(motor.motorstate)
            motor_info["motorstate"] = mstate
            motor_info["motorstate_hex"] = f"0x{mstate:08X}" if mstate else "0x0"

        temps.append(motor_info)

    pelvis_imu = _extract_imu(getattr(msg, "imu_state", None))
    meta = {
        "mode_pr": int(getattr(msg, "mode_pr", 0)),
        "mode_machine": int(getattr(msg, "mode_machine", 0)),
        "tick": int(getattr(msg, "tick", 0)),
        "version": [int(x) for x in getattr(msg, "version", [0, 0])],
    }

    with data_lock:
        motor_data["temperatures"] = temps
        motor_data["positions"] = positions
        motor_data["timestamp"] = now
        robot_status["imu_pelvis"] = pelvis_imu
        robot_status["lowstate_meta"] = meta
        robot_status["timestamp"] = now
        _state_dirty = True


def bms_state_callback(msg):
    """Process rt/lf/bmsstate (battery pack health, cells, current, temps)."""
    global _state_dirty
    try:
        raw_volts = [int(v) for v in msg.bmsvoltage]
        pack_mv = raw_volts[0] if raw_volts and raw_volts[0] > 0 else max(raw_volts or [0])
        pack_v = round(pack_mv / 1000.0, 2)
        current_ma = int(msg.current)
        current_a = round(current_ma / 1000.0, 2)
        power_w = round(pack_v * current_a, 1)

        cells = [int(c) for c in msg.cell_vol if int(c) > 0]
        cell_min = min(cells) if cells else 0
        cell_max = max(cells) if cells else 0
        cell_delta = cell_max - cell_min if cells else 0

        temps = [int(t) for t in msg.temperature if int(t) != 0]

        bms_info = {
            "soc": int(msg.soc),
            "soh": int(msg.soh),
            "voltage_v": pack_v,
            "bms_voltages_v": [round(v / 1000.0, 2) for v in raw_volts if v > 0],
            "current_a": current_a,
            "current_ma": current_ma,
            "power_w": power_w,
            "cycle": int(msg.cycle),
            "temperatures": temps,
            "temp_max": max(temps) if temps else None,
            "cell_count": len(cells),
            "cell_min_mv": cell_min,
            "cell_max_mv": cell_max,
            "cell_delta_mv": cell_delta,
            "cells_mv": cells,
            "bmsstate": [int(x) for x in msg.bmsstate],
            "timestamp": time.time(),
        }
        with data_lock:
            robot_status["bms"] = bms_info
            _state_dirty = True
    except Exception as exc:
        print(f"[BMS] parse warning: {exc}")


def mainboard_state_callback(msg):
    """Process rt/lf/mainboardstate (board temps, fans, status flags)."""
    global _state_dirty
    try:
        temps = [int(t) for t in msg.temperature if int(t) != 0]
        fans = [int(f) for f in msg.fan_state]
        states = [int(s) for s in msg.state]
        mb_info = {
            "temperatures": temps,
            "temp_max": max(temps) if temps else None,
            "fan_state": fans,
            "state": states,
            "timestamp": time.time(),
        }
        with data_lock:
            robot_status["mainboard"] = mb_info
            _state_dirty = True
    except Exception as exc:
        print(f"[MainBoard] parse warning: {exc}")


def secondary_imu_callback(msg):
    """Process rt/lf/secondary_imu (Torso IMU)."""
    global _state_dirty
    try:
        imu = _extract_imu(msg)
        if imu is not None:
            imu["timestamp"] = time.time()
            with data_lock:
                robot_status["imu_torso"] = imu
                _state_dirty = True
    except Exception as exc:
        print(f"[TorsoIMU] parse warning: {exc}")


def collect_pc2_metrics():
    """Collect local PC2 compute telemetry via psutil and /sys/class/thermal."""
    info = {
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

    # Read x86 package thermal zone on Linux
    try:
        thermal_base = "/sys/class/thermal"
        if os.path.isdir(thermal_base):
            best_temp = None
            for entry in sorted(os.listdir(thermal_base)):
                if not entry.startswith("thermal_zone"):
                    continue
                zdir = os.path.join(thermal_base, entry)
                t_file = os.path.join(zdir, "type")
                v_file = os.path.join(zdir, "temp")
                if not (os.path.isfile(t_file) and os.path.isfile(v_file)):
                    continue
                with open(t_file, "r") as f:
                    ztype = f.read().strip()
                with open(v_file, "r") as f:
                    raw = int(f.read().strip())
                if raw <= 0:
                    continue
                temp_c = round(raw / 1000.0, 1)
                if "x86_pkg" in ztype or "coretemp" in ztype:
                    best_temp = temp_c
                    break
                if best_temp is None:
                    best_temp = temp_c
            info["cpu_temp_c"] = best_temp
    except Exception:
        pass

    return info


def init_robot_subscribers(network_interface=None):
    """Initialize CycloneDDS channel factory and all H2 status subscribers."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber

    domain_id = 0
    print(f"Initializing DDS (domain={domain_id}, interface={network_interface})...")
    if network_interface:
        ChannelFactoryInitialize(domain_id, network_interface)
    else:
        ChannelFactoryInitialize(domain_id)

    lowstate_sub = ChannelSubscriber("rt/lowstate", LowState_)
    lowstate_sub.Init(low_state_callback, 10)
    _subscribers.append(lowstate_sub)
    print("  Subscribed: rt/lowstate")

    if ROBOT_TYPE == "H2":
        if BmsState_ is not None:
            bms_sub = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
            bms_sub.Init(bms_state_callback, 10)
            _subscribers.append(bms_sub)
            print("  Subscribed: rt/lf/bmsstate")

        if MainBoardState_ is not None:
            mb_sub = ChannelSubscriber("rt/lf/mainboardstate", MainBoardState_)
            mb_sub.Init(mainboard_state_callback, 10)
            _subscribers.append(mb_sub)
            print("  Subscribed: rt/lf/mainboardstate")

        if IMUState_ is not None:
            imu_sub = ChannelSubscriber("rt/lf/secondary_imu", IMUState_)
            imu_sub.Init(secondary_imu_callback, 10)
            _subscribers.append(imu_sub)
            print("  Subscribed: rt/lf/secondary_imu")

        remote_manager.init_dds()
        hand_manager.init_dds()


def mode_and_host_poll_loop():
    """Background thread polling PC2 host metrics and H2 MotionSwitcher/Loco FSM."""
    msc = None
    loco = None
    fsm_names = {}

    if ROBOT_TYPE == "H2" and not SIMULATE_MODE:
        try:
            from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
                MotionSwitcherClient,
            )

            msc = MotionSwitcherClient()
            msc.SetTimeout(1.5)
            msc.Init()
        except Exception as exc:
            print(f"[MotionSwitcher] init skipped: {exc}")
            msc = None

        try:
            from unitree_sdk2py.h2.loco.h2_loco_client import LocoClient

            loco = LocoClient()
            loco.SetTimeout(1.0)
            loco.Init()
        except Exception as exc:
            print(f"[LocoClient] init skipped: {exc}")
            loco = None

    # Prime psutil cpu_percent
    if psutil is not None:
        psutil.cpu_percent(interval=None)

    while True:
        pc2_info = collect_pc2_metrics()
        mode_info = None

        if SIMULATE_MODE:
            mode_info = {
                "name": "simulation",
                "form": "0",
                "fsm_id": 4,
                "fsm_name": "Simulated Stand",
                "source": "simulator",
            }
        elif msc is not None:
            try:
                code, result = msc.CheckMode()
                if code == 0 and isinstance(result, dict):
                    mode_name = result.get("name", "") or ""
                    mode_form = str(result.get("form", ""))
                    fsm_id = None
                    fsm_name = None

                    if mode_name and loco is not None:
                        try:
                            if not fsm_names:
                                fc, ids, names = loco.GetAvailableFsmIds()
                                if fc == 0 and ids and names:
                                    fsm_names = dict(zip(ids, names))
                            rc, fid = loco.GetFsmId()
                            if rc == 0:
                                fsm_id = fid
                                fsm_name = fsm_names.get(fid, f"FSM {fid}")
                        except Exception:
                            pass

                    mode_info = {
                        "name": mode_name if mode_name else "Developer / Released",
                        "form": mode_form,
                        "fsm_id": fsm_id,
                        "fsm_name": fsm_name if fsm_name else ("Low-Level / Idle" if not mode_name else None),
                        "source": "motion_switcher",
                    }
            except Exception:
                pass

        with data_lock:
            robot_status["pc2"] = pc2_info
            if mode_info is not None:
                robot_status["motion_mode"] = mode_info

        time.sleep(2.5)


def simulator_loop():
    """Generate smooth simulated H2 telemetry when running with --simulate."""
    global _lowstate_msg_count, _last_lowstate_ts, _state_dirty
    t0 = time.monotonic()

    while True:
        t = time.monotonic() - t0
        now = time.time()
        _lowstate_msg_count += 1
        _last_lowstate_ts = now

        temps = []
        positions = []
        for i in range(NUM_MOTORS):
            base = 34.0 + 18.0 * (0.5 + 0.5 * math.sin(t * 0.25 + i * 0.45))
            if i in (3, 9, 12, 14):
                base += 14.0
            t1 = int(round(base))
            t2 = int(round(base + 3 + 2 * math.sin(t * 0.5 + i)))
            q = 0.0
            if i in (15, 22):  # shoulders pitch
                q = 0.25 * math.sin(t * 0.8 + (0 if i == 15 else math.pi))
            elif i in (18, 25):  # elbows
                q = 0.65 + 0.25 * math.sin(t * 0.8)
            elif i == 29:  # head pitch
                q = 0.12 * math.sin(t * 0.6)
            elif i == 30:  # head yaw
                q = 0.35 * math.sin(t * 0.4)
            elif i in (3, 9):  # knees
                q = 0.18 + 0.08 * math.sin(t * 0.5)
            elif i in (0, 6):  # hip pitch
                q = -0.09 - 0.04 * math.sin(t * 0.5)
            elif i in (5, 11):  # ankle pitch
                q = -0.09 - 0.04 * math.sin(t * 0.5)

            temps.append(
                {
                    "motor_id": i,
                    "motor_name": MOTOR_NAMES.get(i, f"Motor {i}"),
                    "mesh_name": MOTOR_TO_MESH.get(i, ""),
                    "surface": t1,
                    "winding": t2,
                    "temp1": t1,
                    "temp2": t2,
                    "avg": round((t1 + t2) / 2.0, 1),
                    "position": round(q, 5),
                    "velocity": round(0.1 * math.cos(t + i), 3),
                    "torque": round(2.5 * math.sin(t * 0.7 + i), 2),
                    "voltage": 65.1,
                    "mode": 1,
                    "motorstate": 0,
                    "motorstate_hex": "0x0",
                }
            )
            positions.append(
                {
                    "motor_id": i,
                    "position": round(q, 5),
                    "link_name": MOTOR_TO_MESH.get(i, None),
                }
            )

        cells = [3620 + int(6 * math.sin(t * 0.2 + k)) for k in range(18)]
        with data_lock:
            motor_data["temperatures"] = temps
            motor_data["positions"] = positions
            motor_data["timestamp"] = now
            robot_status["imu_pelvis"] = {
                "rpy": [round(0.02 * math.sin(t), 4), round(0.015 * math.cos(t), 4), 0.0],
                "rpy_deg": [round(1.1 * math.sin(t), 1), round(0.9 * math.cos(t), 1), 0.0],
                "quaternion": [1.0, 0.0, 0.0, 0.0],
                "gyroscope": [0.0, 0.0, 0.0],
                "accelerometer": [0.0, 0.0, 9.81],
                "temperature": 42,
            }
            robot_status["imu_torso"] = {
                "rpy": [0.0, round(0.02 * math.sin(t * 0.7), 4), 0.0],
                "rpy_deg": [0.0, round(1.1 * math.sin(t * 0.7), 1), 0.0],
                "quaternion": [1.0, 0.0, 0.0, 0.0],
                "gyroscope": [0.0, 0.0, 0.0],
                "accelerometer": [0.0, 0.0, 9.81],
                "temperature": 44,
            }
            robot_status["bms"] = {
                "soc": 78,
                "soh": 100,
                "voltage_v": round(sum(cells) / 1000.0, 2),
                "bms_voltages_v": [round(sum(cells) / 1000.0, 2)],
                "current_a": -2.4,
                "current_ma": -2400,
                "power_w": -156.5,
                "cycle": 12,
                "temperatures": [34, 31, 32, 33, 33],
                "temp_max": 34,
                "cell_count": 18,
                "cell_min_mv": min(cells),
                "cell_max_mv": max(cells),
                "cell_delta_mv": max(cells) - min(cells),
                "cells_mv": cells,
                "bmsstate": [577, 0, 0, 0, 18],
                "timestamp": now,
            }
            robot_status["mainboard"] = {
                "temperatures": [51, 56, 58, 36],
                "temp_max": 58,
                "fan_state": [1, 1, 0, 0, 0, 0],
                "state": [265, 0, 0, 0, 0, 0],
                "timestamp": now,
            }
            robot_status["timestamp"] = now
            _state_dirty = True

        time.sleep(0.08)


def _build_status_payload():
    """Build combined telemetry payload (must be called under data_lock)."""
    now = time.time()
    age = round(now - _last_lowstate_ts, 2) if _last_lowstate_ts > 0 else None
    dds_connected = age is not None and age < 2.5

    robot_status["dds_connected"] = dds_connected
    robot_status["dds_hz"] = round(_current_dds_hz, 1)
    robot_status["lowstate_age"] = age
    robot_status["interface"] = ACTIVE_INTERFACE
    robot_status["remote"] = remote_manager.get_status()
    robot_status["hands"] = hand_manager.get_status()

    return {
        "temperatures": motor_data["temperatures"],
        "positions": motor_data["positions"],
        "timestamp": motor_data["timestamp"] or now,
        "status": dict(robot_status),
    }


def broadcast_loop():
    """Throttled WebSocket emitter (~12 Hz) so 500 Hz DDS never saturates clients."""
    global _lowstate_msg_count, _last_rate_ts, _current_dds_hz, _state_dirty

    interval = 1.0 / 12.0
    last_emit = 0.0

    while True:
        time.sleep(interval)
        mono = time.monotonic()
        dt = mono - _last_rate_ts
        if dt >= 1.0:
            _current_dds_hz = _lowstate_msg_count / dt
            _lowstate_msg_count = 0
            _last_rate_ts = mono

        # Always emit at least once per second for PC2/connection heartbeat,
        # or at 12 Hz whenever fresh telemetry has arrived.
        should_emit = _state_dirty or (mono - last_emit >= 1.0)
        if not should_emit:
            continue

        with data_lock:
            _state_dirty = False
            payload = _build_status_payload()

        last_emit = mono
        socketio.emit("motor_update", payload)


@app.route("/")
def index():
    """Serve the main 3D status monitor page."""
    if ROBOT_TYPE == "H2":
        return render_template("index_h2.html")
    if ROBOT_TYPE == "G1":
        return render_template("index_g1.html")
    return render_template("index_h1.html")


@app.route("/api/motors")
def get_motors():
    """API endpoint for current motor telemetry."""
    with data_lock:
        return jsonify(motor_data)


@app.route("/api/status")
def get_status():
    """API endpoint for full H2 robot & PC2 host status."""
    with data_lock:
        return jsonify(_build_status_payload())


@app.route("/api/motor_mapping")
def get_motor_mapping():
    """API endpoint for motor names, mesh link mapping, and groups."""
    return jsonify(
        {
            "robot_type": ROBOT_TYPE,
            "num_motors": NUM_MOTORS,
            "motor_names": MOTOR_NAMES,
            "motor_to_mesh": MOTOR_TO_MESH,
            "motor_groups": MOTOR_GROUPS,
        }
    )


@app.route("/api/urdf")
def get_urdf():
    """Serve the active robot URDF file."""
    urdf_path = os.path.join(os.path.dirname(__file__), URDF_PATH, URDF_FILENAME)
    try:
        with open(urdf_path, "r") as f:
            return f.read(), 200, {"Content-Type": "application/xml"}
    except Exception as exc:
        return jsonify({"error": str(exc)}), 404


@app.route("/assets/<path:filename>")
def serve_assets(filename):
    """Serve STL meshes, URDFs, and local JavaScript libraries."""
    assets_path = os.path.join(os.path.dirname(__file__), "assets")
    return send_from_directory(assets_path, filename)


@app.route("/assets/js/<path:filename>")
def serve_js(filename):
    """Serve local JavaScript dependencies for offline support."""
    js_path = os.path.join(os.path.dirname(__file__), "assets", "js")
    return send_from_directory(js_path, filename)


@app.route("/api/camera/stream")
def camera_stream():
    """Live MJPEG stream from H2 head camera (VideoClient / videohub)."""
    if SIMULATE_MODE:
        return jsonify({"error": "Camera feed unavailable in simulation mode"}), 503
    try:
        fps = float(request.args.get("fps", 15))
    except (TypeError, ValueError):
        fps = 15.0
    return Response(
        camera_manager.stream_generator(target_fps=fps),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no",
        },
    )


@app.route("/api/camera/snapshot")
def camera_snapshot():
    """Single JPEG frame from H2 head camera."""
    if SIMULATE_MODE:
        return jsonify({"error": "Camera feed unavailable in simulation mode"}), 503
    frame = camera_manager.fetch_frame(max_age=0.05)
    if frame is None:
        return jsonify({"error": camera_manager.get_info().get("error") or "No camera frame available"}), 503
    headers = {"Cache-Control": "no-store, no-cache, must-revalidate, max-age=0"}
    if request.args.get("download") == "1":
        ts = time.strftime("%Y%m%d_%H%M%S")
        headers["Content-Disposition"] = f'attachment; filename="h2_camera_{ts}.jpg"'
    return Response(frame, mimetype="image/jpeg", headers=headers)


@app.route("/api/camera/info")
def camera_info():
    """Return camera stream metadata (resolution, FPS, active viewers, status)."""
    return jsonify(camera_manager.get_info())


# --- Remote Control & BrainCo Hand API Endpoints ---
@app.route("/api/remote/status")
def remote_status():
    """Return current virtual RC state, command catalog, and BrainCo hand telemetry."""
    return jsonify(
        {
            "remote": remote_manager.get_status(),
            "hands": hand_manager.get_status(force_probe=True),
            "commands": RC_COMMANDS,
            "hand_presets": {
                k: {"label": v["label"], "positions": v["positions"]}
                for k, v in BRAINCO_PRESETS.items()
            },
            "finger_names": BRAINCO_FINGER_NAMES,
        }
    )


@app.route("/api/remote/command", methods=["POST"])
def remote_command():
    """Trigger a Unitree H2 RC controller command (short, 2s/5s long press, or double click)."""
    body = request.get_json(silent=True) or {}
    cmd_id = body.get("command")
    transport = str(body.get("transport", "rc")).lower()
    if not cmd_id:
        return jsonify({"ok": False, "error": "Missing 'command' field"}), 400
    res = remote_manager.trigger_command(cmd_id, transport=transport)
    return jsonify(res), (200 if res.get("ok") else 400)


@app.route("/api/remote/estop", methods=["POST"])
def remote_estop():
    """Immediate Emergency Damping (cancels active holds, zeros sticks, sends L2+B + LocoClient.Damp)."""
    res = remote_manager.trigger_estop()
    return jsonify(res), (200 if res.get("ok") else 500)


@app.route("/api/remote/cancel", methods=["POST"])
def remote_cancel():
    """Cancel any in-progress long-press sequence and release RC buttons."""
    remote_manager.cancel_active()
    remote_manager.set_raw_keys([])
    return jsonify({"ok": True})


@app.route("/api/remote/sticks", methods=["POST"])
def remote_sticks():
    """Update virtual RC joystick axes (lx, ly, rx, ry in [-1, 1])."""
    body = request.get_json(silent=True) or {}
    remote_manager.set_sticks(
        body.get("lx", 0.0),
        body.get("ly", 0.0),
        body.get("rx", 0.0),
        body.get("ry", 0.0),
    )
    return jsonify({"ok": True, "sticks": remote_manager.get_status()["sticks"]})


@app.route("/api/remote/raw", methods=["POST"])
def remote_raw():
    """Set raw held RC button keys (list of button names from RC_KEY_BITS)."""
    body = request.get_json(silent=True) or {}
    keys = body.get("keys", [])
    cleaned, mask = remote_manager.set_raw_keys(keys)
    return jsonify({"ok": True, "keys": cleaned, "mask": mask})


@app.route("/api/hands/command", methods=["POST"])
def hands_command():
    """Send preset or custom 6-finger position command to BrainCo hands."""
    body = request.get_json(silent=True) or {}
    res = hand_manager.send_command(
        side=body.get("side", "both"),
        preset=body.get("preset"),
        positions=body.get("positions"),
        speed=body.get("speed", 1.0),
    )
    return jsonify(res), (200 if res.get("ok") else 400)


@app.route("/api/hands/service", methods=["POST"])
def hands_service():
    """Start or stop the local brainco_hand_server bridge process."""
    body = request.get_json(silent=True) or {}
    action = str(body.get("action", "")).lower()
    if action == "start":
        res = hand_manager.start_service()
    elif action == "stop":
        res = hand_manager.stop_service()
    else:
        return jsonify({"ok": False, "error": "action must be 'start' or 'stop'"}), 400
    # Force-refresh cached probe status on next read
    hand_manager.get_status(force_probe=True)
    return jsonify(res), (200 if res.get("ok") else 500)


@socketio.on("rc_sticks")
def handle_ws_rc_sticks(data):
    """Low-latency WebSocket joystick update."""
    if not isinstance(data, dict):
        return
    remote_manager.set_sticks(
        data.get("lx", 0.0),
        data.get("ly", 0.0),
        data.get("rx", 0.0),
        data.get("ry", 0.0),
    )


@socketio.on("rc_raw")
def handle_ws_rc_raw(data):
    """Low-latency WebSocket raw button press/release."""
    if not isinstance(data, dict):
        return
    remote_manager.set_raw_keys(data.get("keys", []))


@socketio.on("disconnect")
def handle_ws_disconnect():
    """Safety fail-safe: zero sticks & raw keys if a client disconnects."""
    remote_manager.zero_sticks()
    remote_manager.set_raw_keys([])


@app.route("/health")
def health():
    """Lightweight health check endpoint."""
    with data_lock:
        age = round(time.time() - _last_lowstate_ts, 2) if _last_lowstate_ts > 0 else None
        return jsonify(
            {
                "status": "ok",
                "robot": ROBOT_TYPE,
                "port": ACTIVE_PORT,
                "interface": ACTIVE_INTERFACE,
                "simulate": SIMULATE_MODE,
                "dds_connected": age is not None and age < 2.5,
                "dds_hz": round(_current_dds_hz, 1),
                "motors_reporting": len(motor_data["temperatures"]),
            }
        )


def main():
    global SIMULATE_MODE, ACTIVE_INTERFACE, ACTIVE_PORT

    parser = argparse.ArgumentParser(description="Unitree H2/G1/H1 3D Web Status Monitor")
    parser.add_argument(
        "--robot",
        "-r",
        type=str,
        choices=["h2", "g1", "h1"],
        default="h2",
        help="Robot type (default: h2)",
    )
    parser.add_argument(
        "--interface",
        "-i",
        type=str,
        default=None,
        help="DDS network interface (default: eth0 for H2)",
    )
    parser.add_argument(
        "--host",
        type=str,
        default=None,
        help="Bind host address (default: 0.0.0.0)",
    )
    parser.add_argument(
        "--port",
        "-p",
        type=int,
        default=None,
        help="HTTP/WebSocket port (default: 8084 for H2)",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="Run with simulated telemetry instead of connecting to DDS",
    )
    args = parser.parse_args()

    SIMULATE_MODE = args.simulate
    load_robot_config(args.robot, simulate=args.simulate)

    host = args.host or DEFAULT_HOST
    port = args.port or DEFAULT_PORT
    iface = args.interface if args.interface is not None else DEFAULT_INTERFACE
    ACTIVE_INTERFACE = iface
    ACTIVE_PORT = port

    if args.simulate:
        print("Starting in SIMULATION mode (no live DDS connection).")
        Thread(target=simulator_loop, daemon=True).start()
    else:
        try:
            init_robot_subscribers(iface)
        except Exception as exc:
            print(f"Error initializing DDS subscribers on {iface}: {exc}")
            print("Starting web server anyway (waiting for robot connection).")

    remote_manager.start()
    Thread(target=mode_and_host_poll_loop, daemon=True).start()
    Thread(target=broadcast_loop, daemon=True).start()

    print("\n" + "=" * 60)
    print(f"  Unitree {ROBOT_TYPE} 3D Web Status Monitor")
    print("=" * 60)
    print(f"  Local URL   : http://localhost:{port}")
    print(f"  Network URL : http://192.168.123.162:{port}")
    print(f"                http://192.168.124.162:{port}")
    print(f"  DDS Iface   : {iface} ({'SIMULATED' if args.simulate else 'LIVE'})")
    print("=" * 60 + "\n")

    try:
        socketio.run(
            app,
            host=host,
            port=port,
            debug=False,
            allow_unsafe_werkzeug=True,
        )
    except KeyboardInterrupt:
        print("\nShutting down Unitree Status Monitor...")


if __name__ == "__main__":
    main()
