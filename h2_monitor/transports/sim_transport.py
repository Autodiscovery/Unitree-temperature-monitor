"""Closed-loop simulation transport backed by H2Simulator."""
from __future__ import annotations

import time
from threading import Event, Thread
from typing import Any, Callable

from ..api_catalog import SERVICES
from ..sim_camera import render_sim_camera_jpeg
from ..simulator import H2Simulator
from .base import BaseTransport


class SimTransport(BaseTransport):
    """Runs H2Simulator at ~25 Hz and executes unitree_api requests with simulated RTT."""

    name = "sim"

    def __init__(
        self,
        on_telemetry: Callable[[dict[str, Any]], None] | None = None,
        on_api_response: Callable[[str, int, int, str], None] | None = None,
        on_log: Callable[[str, str, str], None] | None = None,
        rpc_latency_sec: float = 0.015,
    ):
        super().__init__(on_telemetry=on_telemetry, on_api_response=on_api_response, on_log=on_log)
        self.sim = H2Simulator()
        self.rpc_latency_sec = float(rpc_latency_sec)
        self._stop_ev = Event()
        self._thread: Thread | None = None
        self._rc_packets = 0
        self._rpc_count = 0

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_ev.clear()
        self._thread = Thread(target=self._loop, daemon=True, name="h2-sim-loop")
        self._thread.start()
        self.log("Started closed-loop H2 simulator transport", "info")

    def stop(self) -> None:
        self._stop_ev.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def _loop(self) -> None:
        while not self._stop_ev.is_set():
            snap = self.sim.step()
            snap["dds_connected"] = True
            snap["dds_hz"] = 50.0
            snap["lowstate_age"] = 0.01
            snap["simulate"] = True
            if self.on_telemetry:
                self.on_telemetry(snap)
            time.sleep(0.04)

    def send_api_request(
        self,
        service: str,
        api_id: int,
        req_id: int,
        parameter: str = "",
        noreply: bool = False,
    ) -> bool:
        self._rpc_count += 1
        if self.sim.fault_api_timeout:
            return True  # Drop response intentionally to test timeout watchdog

        def _deliver():
            if self.rpc_latency_sec > 0:
                time.sleep(self.rpc_latency_sec)
            code, data = self.sim.handle_api_request(service, api_id, parameter)
            if not noreply and self.on_api_response:
                self.on_api_response(service, req_id, code, data)

        if self.rpc_latency_sec <= 0:
            _deliver()
        else:
            Thread(target=_deliver, daemon=True, name=f"sim-rpc-{req_id}").start()
        return True

    def send_rc_frame(self, lx: float, ly: float, rx: float, ry: float, keys: int) -> None:
        self._rc_packets += 1
        # Map virtual stick deflection to simulator velocity when in locomotion FSM
        if self.sim.fsm_id in (601, 701, 703) and (abs(lx) > 0.05 or abs(ly) > 0.05 or abs(rx) > 0.05):
            self.sim.handle_api_request(
                "sport",
                7105,
                f'{{"velocity": [{ly * 0.6:.3f}, {-lx * 0.35:.3f}, {-rx * 0.7:.3f}], "duration": 0.25}}',
            )

    def trigger_rc_sim_hint(self, cmd_id: str) -> None:
        self.sim.trigger_rc_command(cmd_id)

    def send_hand_positions(self, side: str, positions: list[float], speed: float) -> bool:
        self.sim.send_hand_positions(side, positions, speed)
        return True

    def manage_hand_service(self, action: str) -> dict[str, Any]:
        return {"ok": True, "message": f"Simulated BrainCo hands already active ({action})"}

    def get_camera_frame(self, max_age: float = 0.04) -> bytes | None:
        snap = self.sim.step()
        return render_sim_camera_jpeg(snap, width=640, height=480)

    def get_camera_info(self) -> dict[str, Any]:
        return {
            "available": True,
            "width": 640,
            "height": 480,
            "size_kb": 18.0,
            "fps": 15.0,
            "source": "sim:/camera/image_raw",
            "error": None,
        }

    def get_topics(self, touch_active: bool = False) -> dict[str, Any]:
        ref = [
            {"topic": "rt/lowstate", "type": "unitree_hg/LowState_", "role": "31-DoF motors + Pelvis IMU", "min_hz": 50, "hz": 50.0, "status": "ok"},
            {"topic": "rt/lf/bmsstate", "type": "unitree_hg/BmsState_", "role": "18S BMS cells, SoC, current", "min_hz": 2, "hz": 5.0, "status": "ok"},
            {"topic": "rt/lf/mainboardstate", "type": "unitree_hg/MainBoardState_", "role": "Mainboard temps & fans", "min_hz": 1, "hz": 2.0, "status": "ok"},
            {"topic": "rt/lf/secondary_imu", "type": "unitree_hg/IMUState_", "role": "Torso IMU", "min_hz": 10, "hz": 20.0, "status": "ok"},
            {"topic": "rt/lf/odommodestate", "type": "unitree_go/SportModeState_", "role": "H2 odometry & velocity", "min_hz": 10, "hz": 20.0, "status": "ok"},
            {"topic": "rt/wirelesscontroller", "type": "unitree_go/WirelessController_", "role": "Virtual RC sticks & combos", "min_hz": 0, "hz": 50.0 if self._rc_packets else 0.0, "status": "idle"},
            {"topic": "rt/brainco/{left,right}/cmd", "type": "unitree_go/MotorCmds_", "role": "BrainCo Revo2 hand commands", "min_hz": 0, "hz": 0.0, "status": "idle"},
        ]
        for svc, meta in SERVICES.items():
            ref.append({
                "topic": meta["dds_req"],
                "type": "unitree_api/Request_",
                "role": f"{meta['label']} requests",
                "min_hz": 0,
                "hz": float(min(10, self._rpc_count)),
                "status": "ok",
            })
        return {"reference": ref, "active": ref if touch_active else [], "transport": "sim"}

    def inject_fault(self, kind: str, **kwargs: Any) -> dict[str, Any]:
        return self.sim.inject_fault(kind, **kwargs)
