# ADR-001: Custom Offline Web HMI vs Lichtblick / Rerun

Status: Accepted  ·  Date: 2026-12-03  ·  Requirements: REQ-001, REQ-006, REQ-014

## Context
Operators need a single-screen 3D thermal/fault monitor and full-capability command console for the Unitree H2 EDU humanoid (31-DoF URDF, 18S BMS, dual IMU, Sport/Loco APIs, Arm Actions, Dance/RC sequences, VUI, BrainCo hands, and head camera) usable both on isolated robot Wi-Fi/LAN without internet and across laptops/phones (360–2560 px).

State-of-the-art robotics visualization tools (2024–2026) were surveyed:
- **Lichtblick** (open-source fork of Foxglove Studio, 2024–2026): Layout-driven 3D URDF/TF, MCAP playback, `foxglove_bridge`.
- **Rerun** (2024–2026): High-throughput Rust/Python multimodal spatial & time-series viewer.
- **Custom H2 Web HMI**: Purpose-built Python + Three.js/plain JS console extending the existing H2 thermal monitor with A2-W safety patterns.

## Options
| Option | Assessment |
|---|---|
| **Custom offline H2 Web HMI** | Zero external runtime/CDN, 31-DoF thermal/fault shader, persistent E-Stop & posture strip, server-enforced interlocks, runs directly on PC2 without Electron/Docker |
| Lichtblick + custom React panels | Strong general ROS 2 debugging & MCAP playback, but requires custom TypeScript panel builds and cannot natively enforce humanoid server-side safety interlocks |
| Rerun viewer + control sidecar | Best-in-class spatial data/perception logging, but designed as a data viewer rather than a safety-interlocked teleop HMI |
| Hybrid (Custom HMI + optional MCAP/ROS 2 topics) | Uses custom HMI for live operation while keeping ROS 2 topics inspectable by Lichtblick/RViz when needed |

## Trade-off
![ADR-001 weighted decision matrix](../figures/adr-001-matrix.svg)

<!-- matrix:start -->
| Option | Humanoid interlocks (0.35) | Offline PC2 deploy (0.25) | 31-DoF thermal/API UX (0.25) | Maintenance effort (0.15) | **Weighted** |
|---|---:|---:|---:|---:|---:|
| **Custom offline H2 Web HMI** ✅ | 5 | 5 | 5 | 3 | **4.70** |
| Lichtblick + custom plugins | 2 | 3 | 3 | 3 | 2.65 |
| Rerun + control sidecar | 2 | 3 | 4 | 2 | 2.75 |

Scores 1 (poor) to 5 (good) and weights are qualitative engineering assessments. Source: [adr_matrices.py](../figures/adr_matrices.py).
<!-- matrix:end -->

## Decision
Retain and refactor the **Custom offline H2 Web HMI** (`templates/index_h2.html`, `assets/h2_ui/`) backed by `h2_monitor/`, while exposing standard ROS 2 topics when running with `--transport ros2` so operators can optionally attach Lichtblick or `ros2 bag` for deep offline replay.

## Consequences
- Zero internet dependency (`assets/js/` bundled locally) and single-command startup on PC2 or simulation laptops.
- All safety interlocks live in Python (`h2_monitor/safety.py`), never solely in browser JS.
- Trade-off: custom UI code must be covered by automated regression tests (`tests/`).
