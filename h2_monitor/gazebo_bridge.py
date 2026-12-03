"""Non-blocking Gazebo Harmonic bridge for Unitree H2 31-DoF simulation.

Publishes all 31 joint targets from H2Simulator (which executes every real
Unitree H2 API ID: sport, arm, vui, motion_switcher, robot_state, dex_hand,
rc_dance, wireless_remote) into Gazebo Harmonic (`gz.transport13`), and syncs
the floating base pose `(x, y, z, roll, pitch, yaw)` asynchronously via
`/world/<world>/set_pose`.
"""
from __future__ import annotations

import io
import math
import time
from threading import Event, Lock, Thread
from typing import Any

# Ordered by motor ID 0..30 matching config_h2.MOTOR_TO_MESH and assets/h2/H2.urdf
MOTOR_JOINT_NAMES: tuple[str, ...] = (
    # Left Leg (0..5)
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_roll_joint",
    "left_ankle_pitch_joint",
    # Right Leg (6..11)
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_roll_joint",
    "right_ankle_pitch_joint",
    # Waist (12..14)
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    # Left Arm (15..21)
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    # Right Arm (22..28)
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
    # Head (29..30)
    "head_pitch_joint",
    "head_yaw_joint",
)


def _euler_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Return `(w, x, y, z)` quaternion from intrinsic XYZ / extrinsic ZYX Euler angles."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return (w, x, y, z)


class GazeboH2Bridge:
    """Publishes 31-DoF H2 joint commands & base poses to a running Gazebo Harmonic world."""

    def __init__(self, world_name: str = "h2_world", model_name: str = "H2"):
        try:
            import gz.transport13
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.double_pb2 import Double
            from gz.msgs10.image_pb2 import Image as GzImage
            from gz.msgs10.pose_pb2 import Pose
        except ImportError as exc:
            raise RuntimeError(f"Gazebo Python bindings (gz.transport13 / gz.msgs10) not available: {exc}") from exc

        self.world_name = world_name
        self.model_name = model_name
        self._Double = Double
        self._Pose = Pose
        self._Boolean = Boolean
        self._node = gz.transport13.Node()
        self._set_pose_service = f"/world/{world_name}/set_pose"
        self._pubs = {
            idx: self._node.advertise(f"/model/{model_name}/joint/{jname}/cmd_pos", Double)
            for idx, jname in enumerate(MOTOR_JOINT_NAMES)
        }
        self._cam_lock = Lock()
        self._latest_raw: tuple[int, int, bytes, float] | None = None
        self._latest_cam: tuple[int, int, bytes, bytes, float] | None = None
        self._encoded_ts: float = 0.0
        self._node.subscribe(GzImage, "/camera/image_raw", self._on_gz_image)

        self._last_pose: tuple[float, float, float, float, float, float] | None = None
        self._pending_pose: tuple[float, float, float, float, float, float] | None = None
        self._pose_lock = Lock()
        self._pose_event = Event()
        self._stop_event = Event()
        self._pose_thread = Thread(target=self._pose_worker, daemon=True, name="h2_gz_pose")
        self._pose_thread.start()

    def _pose_worker(self) -> None:
        while not self._stop_event.is_set():
            self._pose_event.wait(timeout=0.1)
            self._pose_event.clear()
            with self._pose_lock:
                pose_tuple = self._pending_pose
                self._pending_pose = None
            if pose_tuple is None:
                continue
            x, y, z, roll, pitch, yaw = pose_tuple
            qw, qx, qy, qz = _euler_to_quat(roll, pitch, yaw)
            req = self._Pose()
            req.name = self.model_name
            req.position.x = x
            req.position.y = y
            req.position.z = z
            req.orientation.w = qw
            req.orientation.x = qx
            req.orientation.y = qy
            req.orientation.z = qz
            try:
                self._node.request(self._set_pose_service, req, self._Pose, self._Boolean, 120)
            except Exception:
                pass

    def publish_state(self, snapshot: dict[str, Any]) -> None:
        """Publish 31 joint position targets and queue base pose updates when changed."""
        for p in snapshot.get("positions", []):
            mid = int(p.get("motor_id", -1))
            pub = self._pubs.get(mid)
            if pub is not None:
                msg = self._Double()
                msg.data = float(p.get("position", 0.0))
                pub.publish(msg)

        odom = snapshot.get("odom") or {}
        rpy = (snapshot.get("imu_pelvis") or {}).get("rpy") or (0.0, 0.0, 0.0)
        pose_tuple = (
            float(odom.get("x", 0.0)),
            float(odom.get("y", 0.0)),
            float(odom.get("z", 1.04)),
            float(rpy[0]) if len(rpy) > 0 else 0.0,
            float(rpy[1]) if len(rpy) > 1 else 0.0,
            float(odom.get("yaw", 0.0)),
        )
        if self._last_pose is None or any(abs(a - b) > 1e-3 for a, b in zip(pose_tuple, self._last_pose)):
            self._last_pose = pose_tuple
            with self._pose_lock:
                self._pending_pose = pose_tuple
            self._pose_event.set()

    def _on_gz_image(self, msg: Any) -> None:
        w, h = int(msg.width), int(msg.height)
        raw = bytes(msg.data)
        need = w * h * 3
        if w <= 0 or h <= 0 or len(raw) < need:
            return
        with self._cam_lock:
            self._latest_raw = (w, h, raw[:need], time.monotonic())

    def get_latest_camera_frame(self, max_age: float = 1.0) -> tuple[int, int, bytes, bytes, float] | None:
        with self._cam_lock:
            raw_item = self._latest_raw
            cached = self._latest_cam
            encoded_ts = self._encoded_ts
        if raw_item is None:
            return None
        w, h, raw, raw_ts = raw_item
        if (time.monotonic() - raw_ts) > max_age:
            return None
        if cached is not None and encoded_ts == raw_ts:
            return cached
        try:
            from PIL import Image as PilImage
            im = PilImage.frombytes("RGB", (w, h), raw)
            buf = io.BytesIO()
            im.save(buf, format="JPEG", quality=80)
            jpeg = buf.getvalue()
        except Exception:
            return None
        frame = (w, h, raw, jpeg, raw_ts)
        with self._cam_lock:
            self._latest_cam = frame
            self._encoded_ts = raw_ts
        return frame

    def close(self) -> None:
        self._stop_event.set()
        self._pose_event.set()
        if self._pose_thread.is_alive():
            self._pose_thread.join(timeout=0.5)
