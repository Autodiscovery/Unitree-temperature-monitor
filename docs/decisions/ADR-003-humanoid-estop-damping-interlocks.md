# ADR-003: Humanoid E-Stop Damping & Motion Safety Interlocks

Status: Accepted  ·  Date: 2026-12-03  ·  Requirements: REQ-006, REQ-007, REQ-008, REQ-009, REQ-010

## Context
Unlike wheeled quadrupeds (A2-W), a bipedal humanoid relies on active closed-loop balance. Per **ISO 10218:2025** (cybersecurity & networked HMI safety) and the emerging **ISO/CD 25785-1** standard for dynamically stable mobile robots, cutting motor torque (`ZeroTorque`, FSM `0`) on a standing humanoid causes an uncontrolled gravity crash. Additionally, switching posture mid-walk or sending velocity commands while sitting/damped risks hardware damage or falls.

## Options
| Option | Assessment |
|---|---|
| **Compliant Damping E-Stop + Server-Side Interlocks** | E-Stop sends `StopMove` + `Damp (FSM 1)` + RC `L2+B`, latches `estop=True`, gates FSM switches on stillness, gates velocity on locomotion FSMs `{601,701,703}`, requires confirmation for hazardous ops, 2-sample external FSM sync, 0.4 s dead-man watchdog |
| Zero-Torque (`FSM 0`) E-Stop | Drops all motor torque immediately; unsafe when standing upright without gantry/harness |
| Unguarded direct RPC buttons (current H2 popup) | Single misclick can drop torque (`L2+Y`) or start Dance 4 (`1.8 m` sweep) while moving |
| Client-side JS guards only | Bypassed by WebSocket/HTTP race conditions, browser tab freeze, or direct API calls |

## Trade-off
![ADR-003 weighted decision matrix](../figures/adr-003-matrix.svg)

<!-- matrix:start -->
| Option | Bipedal fall safety (0.40) | Race/stale protection (0.25) | Operator clarity (0.20) | Bypass resistance (0.15) | **Weighted** |
|---|---:|---:|---:|---:|---:|
| **Damping E-Stop + server interlocks** ✅ | 5 | 5 | 5 | 5 | **5.00** |
| Zero-Torque (FSM 0) E-Stop | 1 | 3 | 3 | 3 | 2.20 |
| Unguarded direct RPC buttons | 1 | 1 | 3 | 1 | 1.40 |
| Client JS guards only | 3 | 2 | 4 | 1 | 2.65 |

Scores 1 (poor) to 5 (good) and weights are qualitative engineering assessments. Source: [adr_matrices.py](../figures/adr_matrices.py).
<!-- matrix:end -->

## Decision
Implement `SafetyInterlock`, `RequestTracker`, `ThermalMonitor`, and `BatteryMonitor` in `h2_monitor/safety.py` as mandatory server-side gates:
1. **Latched E-Stop (`Space` / header button):** Cancels RC/hand sequences, zeros velocity, sends `StopMove (7105 [0,0,0])` + `Damp (7101 FSM 1)` + RC `L2+B`, and blocks unsafe commands until explicit operator release. While latched, only `Damp (1)`, `Sit (3)`, `Lie Down (803)`, and `Release Arm (99)` are allowed.
2. **Motion-Gated FSM & Posture-Gated Velocity:** Refuse non-emergency FSM/Dance commands while commanded velocity is active or measured linear speed `> 0.05 m/s` or yaw rate `> 0.15 rad/s`. Refuse velocity commands unless active FSM ∈ `{601, 701, 703}` (plus dynamically discovered locomotion FSMs).
3. **Two-Step Confirmation Gate:** Require `confirmed=true` (2-click 3 s arming in UI) for `Zero Torque (0)`, `Lie Down (803)`, `MotionSwitcher ReleaseMode (1003)`, `Dance 1–4`, `Box Out/In`, and disabling `ai_sport`.
4. **External FSM Sync & Dead-Man Watchdog:** Adopt external FSM changes only after 2 identical readings and outside a 3.0 s post-command blanking window (A2-W REQ-033); stop velocity within 0.4 s of input silence with up to 3 confirmed `StopMove` retries.

## Consequences
- Prevents accidental single-click falls and mid-stride mode changes; keeps the physical Unitree RC as the independent hardware override.
- Operators must explicitly click **Release E-Stop** after triggering E-Stop before resuming walking or standing.
