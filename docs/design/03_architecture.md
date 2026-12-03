# 3. Architecture & Data Flow

![H2 Console Architecture](architecture.png)

## 3.1 Layered Design
1. **Presentation Layer (`templates/index_h2.html`, `assets/h2_ui/`):** Zero-CDN Three.js 31-DoF URDF viewer, touch thumb joystick (`pointer: coarse`), sticky header posture/E-Stop strip, and 6-tab dock (`Control`, `Actions`, `VUI & Sys`, `Motors`, `Topics`, `Log`). Subscribes via Socket.IO or automatic SSE (`/api/stream`) fallback.
2. **Server Layer (`h2_monitor/server.py`):** Exposes REST endpoints (`/api/h2/*`, `/api/remote/*`, `/api/hands/*`, `/api/camera/*`, `/api/topics`, `/api/catalog`, `/api/status`) and validates finite floats, integer bounds, and JSON schemas before invoking the controller (`REQ-015`).
3. **Control & Safety Core (`h2_monitor/controller.py`, `h2_monitor/safety.py`):** Single source of truth for all safety interlocks, unique request ID generation, RTT/timeout accounting, thermal/battery hysteresis alerts, 50 Hz active-only RC sequencer, and 12 Hz throttled broadcast emission.
4. **Transport Abstraction (`h2_monitor/transports/`):**
   - `SimTransport`: Closed-loop H2 kinematics, thermal coupling, and fault injection.
   - `Ros2Transport`: `rclpy` pub/sub on `/api/<svc>/*` (with JSON `/h2_sim/api/*` fallback) and on-demand `ActiveTopicScanner`.
   - `Sdk2Transport`: Native `unitree_sdk2py` CycloneDDS (`rt/api/<svc>/*`, `rt/lowstate`, `VideoClient`, `brainco_hand_server`).
