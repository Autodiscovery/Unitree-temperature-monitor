# 8. Risks, Limitations and Open Issues

| ID | Risk / Limitation | Mitigation | Status |
|---|---|---|---|
| R1 | Hardware E-Stop & FSM transitions not yet verified on physical H2 EDU (tested against closed-loop simulator & ROS 2 tests only) | Run all E2E-01..E2E-09 hardware scenarios in `docs/RELIABILITY.md` on overhead gantry before untethered operation | Open (pending hardware) |
| R2 | Dance 1–4 and Box Out/In lack static `h2_loco_api.hpp` constants across some firmware builds | Dual routing uses Virtual RC (`rt/wirelesscontroller`) sequences plus `7008` dynamic FSM discovery and floor-clearance confirmation gates | Mitigated |
| R3 | `flask_socketio` / `unitree_sdk2py` may not be installed in minimal ROS 2 dev environments | Server falls back automatically to Server-Sent Events (`/api/stream`) + HTTP POST (`ADR-002`) | Mitigated |
| R4 | Browser tab freeze or Wi-Fi drop while teleoperating | Server-side 0.4 s dead-man watchdog automatically issues confirmed `StopMove` retries (`REQ-010`) | Mitigated |
| R5 | Onboard MJPEG camera streaming consumes LAN bandwidth when open | On-demand `VideoClient` fetches frames only when `active_viewers > 0` (`ADR-005`) | Mitigated |
