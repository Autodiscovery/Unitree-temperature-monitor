# Tuning Values & Parameter Rationale

- **Velocity limits:** `max_vx=0.8 m/s`, `max_vy=0.4 m/s`, `max_omega=0.8 rad/s` (REQ-010).
- **Dead-man watchdog:** `teleop_timeout=0.4 s`, `stop_retry_period=0.3 s`, `max_stop_attempts=3`.
- **Touch joystick:** dead zone `12%`, expo `1.4` for fine low-speed step control (REQ-010, REQ-014).
- **Thermal alerts:** warn `55.0 C`, critical `75.0 C`, hysteresis `3.0 C` (REQ-011).
- **BMS alerts:** warn `20.0%`, critical `10.0%`, hysteresis `2.0%`, cell delta warn `80 mV` (REQ-011).
- **Stream throttling:** 500 Hz DDS -> `12 Hz` web stream (`~102 kB/s`, inside `120 kB/s` budget, REQ-001).

![Dead-man watchdog](tuning_deadman.svg)

![Joystick response](tuning_joystick.svg)

![Thermal and BMS hysteresis](tuning_hysteresis.svg)

![Stream bandwidth](tuning_bandwidth.svg)
