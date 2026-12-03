# Unitree H2 EDU — 3D Status & Command Console

**Offline-capable, safety-interlocked 3D web console** for the 31-DoF **Unitree H2 EDU** humanoid (`360 px` phone to `2560 px` desktop). Works in **Gazebo Harmonic**, **ROS 2**, **built-in laptop simulation**, and **live PC2 hardware** (`sdk2`).

---

## What do you want to do right now?

| Goal | Jump to |
| :--- | :--- |
| **Run in Gazebo or Laptop Sim** | [1. Run in Simulation](#1-run-in-simulation-pick-one) |
| **Control from your phone** | [2. Open on Your Phone](#2-open-on-your-phone) |
| **Deploy & test on the real H2** | [3. Test on Real H2 Hardware](#3-test-on-real-h2-hardware-step-by-step-checklist) |
| **Learn keys, camera & modes** | [4. Controls & Camera Cheat Sheet](#4-controls--camera-cheat-sheet) |
| **Fix a startup error fast** | [5. Quick Fixes](#5-quick-fixes) |
| **Read APIs, safety & docs** | [6. Deep Reference (Expand When Needed)](#6-deep-reference-expand-when-needed) |

---
<img width="1682" height="1327" alt="Screenshot from 2026-12-03 15-18-45" src="https://github.com/user-attachments/assets/b02dec13-fbe0-467a-aa0f-baf6c23bdd52" />

## 1. Run in Simulation (Pick ONE)

### A. Gazebo Harmonic + Dashboard — Two Terminals (Recommended)

Use two terminals so you can restart the dashboard without closing Gazebo.

- **Terminal 1** — Start Gazebo 3D world + ROS 2 H2 sim + `/camera/image_raw` bridge:
  ```bash
  ./sim/gazebo/launch_h2_gazebo.sh --sim-only
  ```
- **Terminal 2** — Start the web dashboard (use system `/usr/bin/python3` for ROS 2 `rclpy`):
  ```bash
  /usr/bin/python3 dashboard_3d.py --robot h2 --transport ros2 --domain 0 --port 8084
  ```

Expected Terminal 2 output:
```text
==============================================================
  Unitree H2 3D Web Status & Command Console
==============================================================
  Local URL   : http://localhost:8084
  PC2 URL     : http://192.168.123.162:8084
  Transport   : ROS2 (iface=eth0, domain=0)
  Realtime    : SSE + HTTP
==============================================================

 * Serving Flask app 'h2_monitor.server'
 * Debug mode: off

```
<img width="988" height="854" alt="image" src="https://github.com/user-attachments/assets/0bda4174-391c-410b-b105-1d728e45f2f5" />


> [!TIP]
> Prefer one terminal? Run `./sim/gazebo/launch_h2_gazebo.sh` (without `--sim-only`) to launch Gazebo, the ROS 2 bridge, and the dashboard together.

### B. Fast Laptop Sim (Zero ROS 2 / Gazebo Dependencies)

```bash
python3 dashboard_3d.py --robot h2 --simulate --port 8084
```

### C. Headless ROS 2 Mock (No Gazebo Window)

- **Terminal 1:**
  ```bash
  /usr/bin/python3 -m h2_monitor.mock_ros2_robot --domain 0 --rate 30
  ```
- **Terminal 2:**
  ```bash
  /usr/bin/python3 dashboard_3d.py --robot h2 --transport ros2 --domain 0 --port 8084
  ```

👉 **Open [`http://localhost:8084`](http://localhost:8084)** *(legacy views also available via `--robot g1` or `--robot h1`)*.

---

## 2. Open on Your Phone

- **Same Wi-Fi:**
  ```bash
  sudo ufw allow 8084/tcp
  hostname -I
  ```
  Open `http://<laptop-ip>:8084` on your phone browser.
- **Android USB fallback (no Wi-Fi needed):**
  ```bash
  adb reverse tcp:8084 tcp:8084
  ```
  Open `http://localhost:8084` on your phone.

---

## 3. Test on Real H2 Hardware (Step-by-Step Checklist)

> [!CAUTION]
> Keep the H2 supported on a **hoist/gantry** and hold the physical RC (`L2+B` = Damp) for all initial live motion tests.

- [ ] **1. Copy code to PC2 with `rsync`** (from your laptop):
  ```bash
  ./tools/deploy_pc2.sh --dry-run    # preview file list first
  ./tools/deploy_pc2.sh --check      # sync to unitree@192.168.123.162 & verify
  ```
- [ ] **2. Run read-only preflight on PC2**:
  ```bash
  ssh unitree@192.168.123.162
  cd ~/Unitree-temperature-monitor
  /home/unitree/anaconda3/envs/unitree/bin/python tools/hw_preflight.py --interface eth0
  ```
- [ ] **3. Run live `--dry-run` (Telemetry ON, Actuation OFF)**:
  ```bash
  ./start_h2_monitor.sh --dry-run
  ```
  Open `http://192.168.123.162:8084`, confirm the amber **`DRY-RUN`** banner, and verify the 3D URDF mirrors the real robot's joints and IMUs.
- [ ] **4. Run staged live control**:
  ```bash
  ./start_h2_monitor.sh
  ```
  Test in strict order: `Damp (1)` → `Locked Stand (4)` → `Std Walk (701)` → slow drive (`0.15 m/s`) → `Space` (Latched E-Stop).

> [!TIP]
> On real hardware, the dashboard's 3D URDF replicates the physical robot live using the 31-DoF `lowstate` joint encoders and dual Pelvis/Torso IMUs.

---

## 4. Controls & Camera Cheat Sheet

### Keyboard Shortcuts

| Key | Action |
| :--- | :--- |
| `W` / `S` | Walk forward / backward (`vx`) |
| `A` / `D` | Strafe left / right (`vy`) |
| `Q` / `E` | Turn left / right (`vyaw`) |
| `Shift` | Speed boost (up to slider cap) |
| `Space` | **Latched E-Stop** (StopMove + Damp + RC `L2+B`) |
| `C` | Toggle Head Camera MJPEG feed |
| `R` | Toggle RC Pad drawer |
| `Esc` | Deselect highlighted motor |

### 3D Viewport Chips & Modes

| Control | What it does |
| :--- | :--- |
| **Front / Side / Top / Reset / Spin** | Frame the robot's live pose & heading (also auto-focuses on page load/refresh) |
| **Chase** | Third-person camera that follows the robot in real time (sim & hardware) |
| **Heatmap** | Switch between Thermal/Fault coloring and photo-matched titanium finish |
| **Theme** | Switch between Bright Studio (default) and Dark theme |
| **Joystick** | Touch thumbstick + strafe buttons for phone/tablet driving |

- **Walk (`Std Walk 701`):** Stands completely still at zero velocity with arms relaxed straight down.
- **Run (`Running Mode 703`):** Unlocks athletic running gait up to **`2.5 m/s`** (clicking Running Mode auto-sets the speed slider to `1.80 m/s`).

---

## 5. Quick Fixes

| Problem | Fix |
| :--- | :--- |
| `ros2` CLI fails with `rmw_create_node` / stale `CYCLONEDDS_URI` | Run `unset CYCLONEDDS_URI` in that shell |
| `No module named 'rclpy'` with `--transport ros2` | Run with `/usr/bin/python3` instead of a venv Python |
| `No module named 'numpy'` in `uv` venv | Run `uv sync` |
| UI shows old buttons or colors | Hard refresh browser with `Ctrl+Shift+R` |
| Phone cannot load `http://<ip>:8084` | Run `sudo ufw allow 8084/tcp` on the host |

---

## 6. Deep Reference (Expand When Needed)

<details>
<summary><strong>H2 APIs, RC Combos &amp; Camera Topics</strong></summary>

- **Sport / Loco (`sport`):** `7001–7008` GET (incl. `7008` dynamic FSM discovery) and `7101–7109` SET (FSM `0, 1, 2, 3, 4, 601, 701, 703, 802, 803`, BalanceMode, Swing/Stand Height, Velocity, Arm Task, Speed Mode, Punch API `7108`, Arm SDK `7109`).
- **Arm Actions (`arm`):** `7106` ExecuteAction (`#11–#27`, `#99` Release) and `7107` GetActionList.
- **Grouped RC Controls (`rt/wirelesscontroller`):**
  - *Locomotion & Showcase Modes:* `Kung Fu (L1+R1+A)`, `Boxing (L1+R1+B)`, `Ballet (L1+R1+X)`, plus `Damp`, `Stand`, `Zero`, `Lock`.
  - *Dance Mode & Routines:* `Dance 1–4`.
  - *Kung Fu Mode & Moves:* `Kung Fu Moves 1–4 (R2+Up/Down/Left/Right)`.
  - *Box Out / In Sequences:* Active-only 50 Hz RC routines with clearance gates.
- **VUI (`voice`):** `1001` TTS (EN/ZH), `1004` StopPlay, `1005/1006` Volume, `1010` RGB LED, `rt/audio_msg` ASR transcript.
- **System (`motion_switcher` & `robot_state`):** `1001–1003` mode switcher, `1001/1003/1006` onboard service toggles & firmware query, plus an ID-tracked **Raw API Publisher**.
- **BrainCo Revo2 Hands:** 6-DoF finger presets & individual joint sliders.
- **Head Camera Topics (Sim & Hardware):** Subscribes to `/camera/image_raw`, `/camera/image_raw/compressed`, and `/camera/color/image_raw` (streamed via `/api/camera/snapshot` and `/api/camera/stream`).

</details>
<img width="500" height="658" alt="Screenshot from 2026-12-03 13-34-46" src="https://github.com/user-attachments/assets/3e8c7683-bce1-4808-b9a4-654e04d64c45" />

<details>
<summary><strong>6-Layer Safety Interlocks (ISO/CD 25785-1 &amp; A2-W Pattern)</strong></summary>

1. **Latched E-Stop (`Space` or Header Button):** Cancels sequences, sends confirmed `StopMove (7105 [0,0,0])` + compliant `Damp (7101 FSM 1)` + RC `L2+B`, and blocks unsafe actions until explicit release.
2. **Motion & Posture Gating:** Refuses FSM/Dance transitions while moving (`> 0.05 m/s` or `> 0.15 rad/s`); blocks velocity commands outside active locomotion FSMs (`601`, `701`, `703`).
3. **2-Tap Confirmation Gates:** Required for `Zero Torque (0)`, `Lie Down (803)`, `MotionSwitcher ReleaseMode (1003)`, `Dance 1–4`, `Box Out/In`, and disabling `ai_sport`.
4. **Dead-Man Watchdog:** Auto-stops within `0.4 s` of silence (3 confirmed retries).
5. **2-Sample External RC Sync:** Tracks physical remote-controller state changes cleanly without fighting the operator.
6. **Hardware `--dry-run` Gate:** Suppresses all mutating RPC/RC/hand writes on real hardware while streaming live telemetry.

</details>

<details>
<summary><strong>Engineering Docs, Slides &amp; Verification Commands</strong></summary>

```bash
node --check assets/h2_ui/app.js
python3 docs/figures/adr_matrices.py
python3 tools/plot_tuning.py
pytest -v --junitxml=reports/junit.xml
python3 tools/traceability.py --junit reports/junit.xml
python3 tools/test_report.py
python3 tools/build_ddd.py
```

- **Design Description Document:** [`docs/design/Unitree_H2_Dashboard_DDD.docx`](docs/design/Unitree_H2_Dashboard_DDD.docx)
- **Requirements & Traceability:** [`docs/requirements/requirements.yaml`](docs/requirements/requirements.yaml)
- **Architecture Decision Records:** [`ADR-001`](docs/decisions/ADR-001-custom-hmi-vs-lichtblick-rerun.md) · [`ADR-002`](docs/decisions/ADR-002-pluggable-transport-ros2-sdk2-sim.md) · [`ADR-003`](docs/decisions/ADR-003-humanoid-estop-damping-interlocks.md) · [`ADR-004`](docs/decisions/ADR-004-dual-rpc-and-rc-command-routing.md) · [`ADR-005`](docs/decisions/ADR-005-video-mjpeg-on-demand-vs-webrtc.md)
- **Reliability & Hardware E2E Plan:** [`docs/RELIABILITY.md`](docs/RELIABILITY.md)
- **Tuning Plots & Notes:** [`docs/figures/TUNING.md`](docs/figures/TUNING.md)
- **HTML Verification Report:** [`reports/index.html`](reports/index.html)
- **Presentation Deck (local, gitignored):** `presentation/Unitree_H2_Status_Command_Console.pptx`

</details>
