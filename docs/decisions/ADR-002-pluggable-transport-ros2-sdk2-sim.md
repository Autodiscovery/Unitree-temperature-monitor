# ADR-002: Pluggable Backend Transport (sim / ros2 / sdk2)

Status: Accepted  ·  Date: 2026-12-03  ·  Requirements: REQ-002, REQ-012, REQ-013

## Context
The dashboard must first be tested in H2 simulation on a ROS 2 Jazzy development workstation (where `unitree_sdk2py` and `unitree_api` C++/Python bindings may or may not be compiled) and then deployed onto the physical Unitree H2 EDU onboard PC2 (Ubuntu 22.04 with `unitree_sdk2py` CycloneDDS, optionally without a running `rosbridge_suite`).

The A2-W reference dashboard (`a2w_dashboard`) uses a pure ROS 2 node + `rosbridge` WebSocket on port 9090. Recent 2024–2026 ROS 2 stacks also use `rmw_zenoh_cpp` for WAN routing.

## Options
| Option | Assessment |
|---|---|
| **Pluggable Transport (`sim` / `ros2` / `sdk2`) behind one Flask+Controller core** | Single safety/API core runs identically in built-in closed-loop sim, over ROS 2 topics (`/api/*`), or directly via `unitree_sdk2py` on PC2; no `rosbridge` dependency |
| Pure ROS 2 node + `rosbridge` (exact A2-W stack) | Clean ROS 2 separation, but requires `rosbridge_suite` and compiled `unitree_api`/`unitree_hg` packages on PC2 |
| `unitree_sdk2py`-only (current `dashboard_3d.py`) | Works on PC2, but cannot speak ROS 2 `/api/*` topics or integrate cleanly with ROS 2 simulation |
| `rmw_zenoh_cpp` router + bridge | Great over lossy WAN/cellular, but adds router/bridge complexity on local H2 LAN where Unitree `ai_sport` uses CycloneDDS |

## Trade-off
![ADR-002 weighted decision matrix](../figures/adr-002-matrix.svg)

<!-- matrix:start -->
| Option | Sim + ROS2 + PC2 parity (0.35) | Zero rosbridge dep (0.25) | Safety code reuse (0.25) | Simplicity (0.15) | **Weighted** |
|---|---:|---:|---:|---:|---:|
| **Pluggable sim/ros2/sdk2** ✅ | 5 | 5 | 5 | 4 | **4.85** |
| Pure ROS2 + rosbridge | 3 | 1 | 4 | 3 | 2.75 |
| SDK2-only (monolith) | 2 | 5 | 3 | 4 | 3.30 |
| rmw_zenoh + bridge | 4 | 2 | 4 | 2 | 3.20 |

Scores 1 (poor) to 5 (good) and weights are qualitative engineering assessments. Source: [adr_matrices.py](../figures/adr_matrices.py).
<!-- matrix:end -->

## Decision
Implement a pluggable `BaseTransport` interface (`h2_monitor/transports/`) with three concrete backends selected by `--transport {auto,sim,ros2,sdk2}`:
1. `SimTransport` — wraps closed-loop `H2Simulator` for immediate zero-dependency testing and fault injection.
2. `Ros2Transport` — communicates over ROS 2 topics (`/api/<svc>/{request,response}`, `/lowstate`, `/lf/*`, `/wirelesscontroller`, `/brainco/*`) using `unitree_api`/`unitree_hg`/`unitree_go` when available or structured JSON `std_msgs/String` fallback topics (`/h2_sim/api/*`) when Unitree IDLs are absent; paired with standalone `h2_monitor/mock_ros2_robot.py`.
3. `Sdk2Transport` — connects directly via `unitree_sdk2py` CycloneDDS on PC2 (`rt/api/<svc>/*`, `rt/lowstate`, `VideoClient`, BrainCo service).

## Consequences
- Every safety interlock, request ID tracker, and UI workflow tested in `sim` or `ros2` exercises the exact same controller code path used on the real H2.
- `flask_socketio` is optional: server falls back gracefully to Server-Sent Events (`/api/stream`) + HTTP POST when `flask_socketio` is not installed.
