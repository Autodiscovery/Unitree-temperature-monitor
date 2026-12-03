"""Abstract transport interface and topic rate tracking helpers."""
from __future__ import annotations

import time
from abc import ABC, abstractmethod
from typing import Any, Callable


class TopicMetric:
    """Tracks message rate (Hz) and approximate bandwidth (kB/s) for a topic."""

    def __init__(self, topic: str, msg_type: str, role: str, min_hz: float = 0.0):
        self.topic = topic
        self.msg_type = msg_type
        self.role = role
        self.min_hz = float(min_hz)
        self.count = 0
        self.bytes = 0
        self.last_ts = 0.0

    def mark(self, nbytes: int = 0) -> None:
        self.count += 1
        self.bytes += max(0, int(nbytes))
        self.last_ts = time.time()


class BaseTransport(ABC):
    """Unified interface implemented by SimTransport, Ros2Transport, and Sdk2Transport."""

    name: str = "base"

    def __init__(
        self,
        on_telemetry: Callable[[dict[str, Any]], None] | None = None,
        on_api_response: Callable[[str, int, int, str], None] | None = None,
        on_log: Callable[[str, str, str], None] | None = None,
    ):
        self.on_telemetry = on_telemetry
        self.on_api_response = on_api_response
        self.on_log = on_log

    def log(self, text: str, level: str = "info") -> None:
        if self.on_log:
            self.on_log(text, level, self.name)

    @abstractmethod
    def start(self) -> None:
        """Start transport threads/subscribers."""

    @abstractmethod
    def stop(self) -> None:
        """Cleanly shut down transport resources."""

    @abstractmethod
    def send_api_request(
        self,
        service: str,
        api_id: int,
        req_id: int,
        parameter: str = "",
        noreply: bool = False,
    ) -> bool:
        """Publish a unitree_api Request."""

    @abstractmethod
    def send_rc_frame(self, lx: float, ly: float, rx: float, ry: float, keys: int) -> None:
        """Publish a WirelessController frame."""

    @abstractmethod
    def send_hand_positions(self, side: str, positions: list[float], speed: float) -> bool:
        """Publish 6-DoF BrainCo hand target."""

    def manage_hand_service(self, action: str) -> dict[str, Any]:
        return {"ok": False, "error": f"Hand service control not supported on {self.name}"}

    def trigger_rc_sim_hint(self, cmd_id: str) -> None:
        """Optional hook so simulator animates RC-only commands (Dance/Box)."""

    def get_camera_frame(self, max_age: float = 0.04) -> bytes | None:
        return None

    def get_camera_info(self) -> dict[str, Any]:
        return {
            "available": False,
            "simulate": self.name == "sim",
            "width": None,
            "height": None,
            "fps": 0.0,
            "size_kb": 0.0,
            "active_viewers": 0,
            "error": "Camera feed unavailable on this transport",
        }

    def stream_camera(self, target_fps: float = 15.0):
        target_fps = max(1.0, min(25.0, float(target_fps)))
        interval = 1.0 / target_fps
        stop_ev = getattr(self, "_stop_ev", None)
        while not (stop_ev is not None and stop_ev.is_set()):
            t0 = time.monotonic()
            frame = self.get_camera_frame(max_age=interval * 0.75)
            if frame is not None:
                yield (
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(frame)).encode("ascii")
                    + b"\r\n\r\n"
                    + frame
                    + b"\r\n"
                )
                sleep_for = interval - (time.monotonic() - t0)
                if sleep_for > 0:
                    if stop_ev is not None:
                        stop_ev.wait(sleep_for)
                    else:
                        time.sleep(sleep_for)
            else:
                if stop_ev is not None:
                    stop_ev.wait(0.25)
                else:
                    time.sleep(0.25)

    def get_topics(self, touch_active: bool = False) -> dict[str, Any]:
        return {"reference": [], "active": [], "transport": self.name}

    def inject_fault(self, kind: str, **kwargs: Any) -> dict[str, Any]:
        return {"ok": False, "error": f"Fault injection only supported in simulation mode (active: {self.name})"}
