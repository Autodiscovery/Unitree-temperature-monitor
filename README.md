# Unitree H2 EDU 3D Status & Command Console

Offline-capable, safety-interlocked 3D web console for the **Unitree H2 EDU** (31-DoF humanoid), supporting desktop laptops and **smartphone / touch-screen field operation** (`360 px`–`2560 px`). Also retains legacy `--robot g1` and `--robot h1` views.

## Quick Start

### 1. Built-In Closed-Loop H2 Simulation (Recommended First Test)
Runs the full 31-DoF H2 physics, thermal, 18S BMS, dual-IMU, and RPC simulator with zero hardware or ROS 2 dependencies:

```bash
python3 dashboard_3d.py --robot h2 --port 8084 --simulate
```

Open **http://localhost:8084** (or open from your phone on the same Wi-Fi via `http://<your-ip>:8084`).

### 2. ROS 2 Simulation Mode (Two Terminals, Compatible with `unitree_mujoco`)
Terminal 1 — start the standalone ROS 2 mock H2 responder (responds to `/api/{sport,arm,voice,motion_switcher,robot_state}/request` and publishes simulated H2 telemetry):
```bash
python3 -m h2_monitor.mock_ros2_robot --domain 0 --rate 30
```
Terminal 2 — start the dashboard using `--transport ros2`:
```bash
python3 dashboard_3d.py --robot h2 --transport ros2 --domain 0 --port 8084
```

### 3. Physical Unitree H2 EDU (PC2, Port 8084)
```bash
./start_h2_monitor.sh
# Or explicitly:
/home/unitree/anaconda3/envs/unitree/bin/python dashboard_3d.py --robot h2 --transport sdk2 --interface eth0 --port 8084
```
Open `http://localhost:8084`, `http://192.168.123.162:8084`, or `http://192.168.124.162:8084`.

---

## Features & Verified H2 APIs

- **3D Thermal, Fault & Pose Viewer:** Official 31-DoF H2 URDF & STL meshes (`assets/h2/`), surface/winding/avg/fault coloring, live joint poses, Pelvis vs Torso IMU artificial horizon, 18S BMS cell delta monitoring, and PC2 host stats.
- **Safety Interlocks (ISO/CD 25785-1 & A2-W Pattern):**
  - **Latched E-Stop (`Space` or Header Button):** Cancels sequences, sends confirmed `StopMove (7105 [0,0,0])` + compliant `Damp (7101 FSM 1)` + RC `L2+B`, and blocks unsafe actions until explicit operator release.
  - **Motion & Posture Gating:** Refuses FSM/Dance transitions while moving (`> 0.05 m/s` or `> 0.15 rad/s`); blocks velocity commands outside active locomotion FSMs (`601`, `701`, `703`).
  - **2-Tap Confirmation Gates:** Required for `Zero Torque (0)`, `Lie Down (803)`, `MotionSwitcher ReleaseMode (1003)`, `Dance 1–4`, `Box Out/In`, and disabling `ai_sport`.
  - **Dead-Man Watchdog & 2-Sample External Sync:** Auto-stops within `0.4 s` of silence (3 confirmed retries) and tracks physical RC changes cleanly.
- **Full H2 API ID Coverage:**
  - **Sport / Loco (`sport`):** `7001–7008` GET (incl. `7008` dynamic FSM discovery) and `7101–7109` SET (FSM `0,1,2,3,4,601,701,703,802,803`, BalanceMode, Swing/Stand Height, Velocity, Arm Task, Speed Mode, Punch API `7108`, Arm SDK `7109`).
  - **Arm Actions (`arm`):** `7106` ExecuteAction (`#11–#27`, `#99` Release) + `7107` GetActionList.
  - **Dance 1–4 & Box Out/In (`rt/wirelesscontroller`):** Active-only 50 Hz RC sequences with clearance warnings.
  - **VUI (`voice`):** `1001` TTS (EN/ZH), `1004` StopPlay, `1005/1006` Volume, `1010` RGB LED, `rt/audio_msg` ASR transcript.
  - **System (`motion_switcher` & `robot_state`):** `1001–1003` mode switcher, `1001/1003/1006` onboard service toggles & firmware query, plus an ID-tracked **Raw API Publisher**.
  - **BrainCo Revo2 Hands & Head Camera:** 6-DoF finger presets/sliders + on-demand `VideoClient` MJPEG feed (`C`).
- **Smartphone & Touch Friendly:** Responsive layout down to `360 px` with sticky posture/E-Stop header, `≥ 44 px` touch targets, `visualViewport` height tracking, and a touch thumb driving joystick + strafe buttons.

## Engineering & Verification

```bash
node --check assets/h2_ui/app.js
python3 docs/figures/adr_matrices.py
python3 tools/plot_tuning.py
pytest -v --junitxml=reports/junit.xml
python3 tools/traceability.py --junit reports/junit.xml
python3 tools/test_report.py
python3 tools/build_ddd.py
```

Key engineering artifacts:
- Requirements & Traceability: `docs/requirements/requirements.yaml`, `reports/traceability.md`
- Architecture Decision Records: `docs/decisions/ADR-001..005.md`
- Design Description Document: `docs/design/Unitree_H2_Dashboard_DDD.docx`
- Reliability & Hardware E2E Plan: `docs/RELIABILITY.md`
- Verification Report: `reports/index.html`
