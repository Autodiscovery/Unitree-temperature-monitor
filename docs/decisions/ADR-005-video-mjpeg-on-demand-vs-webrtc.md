# ADR-005: On-Demand Head Camera MJPEG vs WebRTC Video Pipeline

Status: Accepted  ·  Date: 2026-12-03  ·  Requirements: REQ-001, REQ-014

## Context
The H2 head binocular camera is served onboard via Unitree's `VideoClient` (`videohub`). State-of-the-art WAN teleoperation systems (2024–2026) often stream H.264/H.265 over **WebRTC** for adaptive bitrate and NAT traversal, while local LAN robotics consoles (such as A2-W ADR-010 and the existing H2 monitor) decode or pull JPEG frames on demand and serve `multipart/x-mixed-replace` MJPEG over plain HTTP.

## Options
| Option | Assessment |
|---|---|
| **On-Demand `VideoClient` MJPEG over HTTP** | Zero idle CPU/DDS load (fetches only when `active_viewers > 0`), works natively in browser `<img>` over HTTP/LAN with zero signaling/ICE servers |
| WebRTC H.264/H.265 (`aiortc` / GStreamer) | Lower bandwidth over cellular WAN, but requires STUN/TURN/signaling, SDP negotiation, and higher complexity on PC2 |
| Unthrottled continuous JPEG polling | Wastes PC2 CPU and DDS bandwidth even when camera popup is closed |

## Trade-off
![ADR-005 weighted decision matrix](../figures/adr-005-matrix.svg)

<!-- matrix:start -->
| Option | Plain HTTP offline UX (0.35) | Zero idle overhead (0.30) | PC2 setup simplicity (0.20) | WAN bandwidth eff. (0.15) | **Weighted** |
|---|---:|---:|---:|---:|---:|
| **On-demand VideoClient MJPEG** ✅ | 5 | 5 | 5 | 2 | **4.55** |
| WebRTC H.264/H.265 | 2 | 4 | 2 | 5 | 3.05 |
| Continuous JPEG polling | 5 | 1 | 5 | 1 | 3.20 |

Scores 1 (poor) to 5 (good) and weights are qualitative engineering assessments. Source: [adr_matrices.py](../figures/adr_matrices.py).
<!-- matrix:end -->

## Decision
Use **on-demand `VideoClient` MJPEG** (`/api/camera/stream?fps=...` + `/api/camera/snapshot`) for local LAN/Wi-Fi operation, keeping `active_viewers` reference-counted so idle overhead is zero, while allowing future WebRTC extension if off-site WAN teleoperation is needed.

## Consequences
- Instantaneous popup open/close (`C` shortcut) with configurable FPS (5–25 FPS) and JPEG download snapshots.
- In `--simulate` mode, `/api/camera/info` clearly reports simulation status without blocking startup.
