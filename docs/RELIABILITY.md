# Reliability & End-to-End Verification Plan (CLAUDE.md §5)

## 1. End-to-End Hardware Verification (Operator Runs on Physical H2 EDU)
Before untethered operation, verify each scenario with the H2 on an overhead gantry / safety harness:

| ID | Scenario | Pass Criterion | Linked REQs |
|---|---|---|---|
| E2E-01 | Cold boot on PC2 (`systemctl status h2-status-monitor`) | Dashboard reachable at `:8084`, 31 motors & 18S BMS streaming at ≥ 12 Hz | REQ-001, REQ-014 |
| E2E-02 | FSM progression: Damp (1) → Locked Stand (4) → Walk (601) → Sit (3) | Every RPC ID confirmed `code=0`, 3D URDF pose matches physical H2 | REQ-002, REQ-003 |
| E2E-03 | Velocity block & motion gate | Velocity rejected in Locked Stand (4); Sit (3) refused while walking | REQ-007 |
| E2E-04 | Browser E-Stop (`Space` or red button) while walking slowly | `StopMove` + `Damp (1)` + RC `L2+B` latch E-Stop within ≤ 0.2 s; robot settles safely | REQ-006 |
| E2E-05 | Dead-man link loss (close tab or drop Wi-Fi while holding touch joystick) | `StopMove` sent ≤ 0.4 s after last heartbeat and confirmed on `/api/sport/response` | REQ-010 |
| E2E-06 | External physical RC override (press `L2+B` on physical RC) | Dashboard reflects `FSM 1 (Damp)` after 2 readings and outside 3 s blanking | REQ-009 |
| E2E-07 | Arm Actions (`#26 High Wave`, `#99 Release`), VUI (`1001 TTS`, `1010 LED`), BrainCo Hands (`Fist`, `Open`) | All hardware subsystems respond with `code=0` and RTT logged | REQ-004, REQ-005 |
| E2E-08 | Head Camera MJPEG popup open & close | Streams live frames when open; `active_viewers` returns to 0 on close | REQ-001 |
| E2E-09 | Smartphone field test (360–430 px mobile browser) | Zero horizontal scroll; touch thumb joystick drives & stops cleanly on lift | REQ-014 |

## 2. Soak & Endurance Testing
- **4-hour telemetry soak:** Run dashboard against H2 / `unitree_mujoco` for 4 h; verify RSS memory growth < 10 %, zero uncaught thread exceptions, and steady 12 Hz SSE/WebSocket frame delivery.
- **Cycle-life sequence test:** 200 repeated `Stand (4) ↔ Walk (601)` & BrainCo `Open ↔ Fist` cycles in simulation/hardware-on-gantry; verify 0 orphaned pending requests in `RequestTracker`.

## 3. Fault Injection Matrix
| Fault | Simulation / Hardware Method | Expected Behaviour |
|---|---|---|
| Motor overheat (`≥ 75 °C`) | Sim Fault button (`overheat`) or heat test | Critical thermal banner + Event Log error; hysteresis holds alert until `< 72 °C` |
| Motor fault bitmask | Sim Fault (`motor_fault`) | Motor row & 3D link turn red; fault count badge in header |
| 18S BMS critical / cell Δ | Sim Fault (`critical_battery` / `cell_imbalance`) | Red critical banner at `≤ 10 %` and cell imbalance warning at `≥ 80 mV` |
| RPC reply loss / timeout | Sim Fault (`api_timeout`) or disconnect service | `RequestTracker` times out pending ID after `2.5 s` with code `3104` warning |
| Malformed / fuzzed JSON | `tests/test_fuzz_and_reliability.py` | HTTP `400` returned, server stays alive, zero unsafe commands sent |

## 4. Simulation at Scale & Replay
- **ROS 2 Mock + `unitree_mujoco`:** Run `python3 -m h2_monitor.mock_ros2_robot` and `python3 dashboard_3d.py --transport ros2` before every field deployment.
- **Field replay:** Record ROS 2 bags (`ros2 bag record /lowstate /lf/bmsstate /api/sport/request /api/sport/response`) during hardware runs and replay with `ros2 bag play` against `--transport ros2` for regression checks.

## 5. Failure & MTBF Tracking
Log field incidents with commit SHA, transport mode, Event Log export, and root cause. Track `MTBF = Operating Hours / Safety-Relevant Failures` per release.
