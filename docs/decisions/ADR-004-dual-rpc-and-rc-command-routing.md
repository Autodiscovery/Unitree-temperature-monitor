# ADR-004: Dual RPC (`unitree_api`) & Virtual RC (`rt/wirelesscontroller`) Routing

Status: Accepted  ·  Date: 2026-12-03  ·  Requirements: REQ-003, REQ-004, REQ-005

## Context
Inspecting Unitree's `unitree_sdk2` (`h2_loco_api.hpp`, `g1_arm_action_api.py`, `g1_audio_api.py`, `motion_switcher_api.py`, `robot_state_api.py`) and the official H2 RC card (`remotecontrol.html`, v1.0.3.1) shows that:
- Locomotion modes, height/gait settings, punch (`7108`), and arm SDK enable (`7109`) use **`sport` RPC IDs (`7001–7109`)**.
- Social/upper-body gestures use **`arm` RPC (`7106`/`7107`)**, audio/RGB LEDs use **`voice` RPC (`1001–1010`)**, controller ownership uses **`motion_switcher` (`1001–1003`)**, and service toggles use **`robot_state` (`1001–1006`)**.
- However, **Dance 1–4** and **Box Out/In** sequences are defined on the H2 RC controller (`R1+D-pad`, `L1+Up/Down`, `2× START/SELECT`) and are not assigned static `h2_loco_api.hpp` constants across all firmware builds (though `7008 GetAvailableFsmIds` may expose firmware-specific FSMs).

## Options
| Option | Assessment |
|---|---|
| **Dual Routing: Direct ID-tracked `unitree_api` RPCs + Dynamic `7008`/`7107` Discovery + Virtual RC fallback** | Confirmed request/response tracking for all RPCs, automatic discovery of firmware-specific FSM/arm IDs, and faithful RC timing sequences for Dance 1–4 & Box Out/In |
| Virtual RC (`rt/wirelesscontroller`) only | No return codes, no confirmation, no velocity clamping, no VUI/Service/Punch/Height APIs |
| Static `unitree_api` IDs only | Cannot trigger Dance 1–4 or Box Out/In on firmware where those remain RC-only |

## Trade-off
![ADR-004 weighted decision matrix](../figures/adr-004-matrix.svg)

<!-- matrix:start -->
| Option | Confirmed feedback (0.35) | Full H2 coverage (0.30) | Firmware adaptability (0.20) | Simplicity (0.15) | **Weighted** |
|---|---:|---:|---:|---:|---:|
| **Dual RPC + 7008/7107 + RC fallback** ✅ | 5 | 5 | 5 | 3 | **4.70** |
| Virtual RC (wirelesscontroller) only | 1 | 2 | 2 | 5 | 2.10 |
| Static unitree_api IDs only | 5 | 3 | 2 | 4 | 3.65 |

Scores 1 (poor) to 5 (good) and weights are qualitative engineering assessments. Source: [adr_matrices.py](../figures/adr_matrices.py).
<!-- matrix:end -->

## Decision
Route every command with a dedicated Unitree API ID through `unitree_api` (`Request`/`Response`) with unique increasing `identity.id` tracking (`RequestTracker`), periodically poll `sport 7008` and `arm 7107` to surface firmware-supported IDs dynamically, and retain the active-only 50 Hz Virtual RC transmitter (`rt/wirelesscontroller` with 8 zero frames on release) for Dance 1–4, Box Out/In, and the virtual dual-stick/raw RC pad.

## Consequences
- Full parity with Unitree H2 capabilities regardless of firmware revision.
- Both RPC calls and RC sequences flow through `SafetyInterlock` and appear in the unified Event Log.
