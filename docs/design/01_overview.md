# 1. Purpose, Scope and System Overview

The **Unitree H2 3D Status & Command Console** (`Unitree-temperature-monitor`, branch `H2`) provides a unified, offline-capable web operator station for the **Unitree H2 EDU** 31-DoF humanoid robot (while preserving legacy G1/H1 support).

It extends the original 3D thermal viewer into a full-capability, safety-interlocked command console inspired by Autodiscovery's `a2w_dashboard` architecture:

1. **Real-Time 3D Diagnostics:** Renders the official 31-DoF H2 URDF and STL meshes in Three.js with surface/winding/fault color overlays, live joint articulation, dual-IMU artificial horizon (Pelvis vs Torso), 18S BMS cell monitoring, mainboard thermal/fan state, and PC2 compute host health.
2. **Full Unitree H2 API Control (`unitree_api`):** Exposes verified API IDs across all 5 onboard services—`sport` (`7001–7109`, including dynamic `7008` FSM discovery), `arm` (`7106/7107` gestures `11–27, 99`), `voice` (`1001–1010` TTS, volume, RGB LED, ASR), `motion_switcher` (`1001–1003`), and `robot_state` (`1001–1006`)—with unique strictly increasing request IDs, round-trip latency tracking, and timeout detection.
3. **Virtual RC & Dexterous Hands:** Preserves active-only 50 Hz `rt/wirelesscontroller` sequences for Dance 1–4 (with floor-clearance badges), Box Out/In, and mode switching, plus BrainCo Revo2 6-DoF hand control.
4. **Humanoid-First Safety:** Implements latched compliant-damping E-Stop (`StopMove + FSM 1 Damp + RC L2+B`), motion-gated FSM switches, posture-gated velocity commands, two-tap confirmation gates, 2-sample external FSM sync, and a 0.4 s dead-man watchdog.
5. **Pluggable Transports & Responsive Mobile UI:** Runs identically across the built-in closed-loop simulator (`sim`), ROS 2 topics (`ros2` + `mock_ros2_robot`), and live CycloneDDS on PC2 (`sdk2`), across 360–2560 px viewports with touch thumb joystick support.
