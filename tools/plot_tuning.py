#!/usr/bin/env python3
"""Generate parameter tuning & system trade-off plots (CLAUDE.md §5).

    python3 tools/plot_tuning.py   # -> docs/figures/tuning_*.svg/.png and TUNING.md

Plots:
  1. Dead-man velocity watchdog & StopMove retry timeline (REQ-010).
  2. Touch / virtual joystick dead-zone + expo response curve (REQ-010, REQ-014).
  3. Motor thermal & 18S BMS SoC hysteresis curves (REQ-011).
  4. DDS 500 Hz -> 12 Hz WebSocket/SSE throttling bandwidth savings (REQ-001).
"""
from __future__ import annotations

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from h2_monitor.safety import SafetyConfig, shape_joystick  # noqa: E402

OUT = os.path.join(ROOT, "docs", "figures")
plt.rcParams.update({"font.size": 9.5, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 115})


def save(fig, name: str) -> None:
    fig.tight_layout()
    for ext in ("svg", "png"):
        fig.savefig(os.path.join(OUT, f"{name}.{ext}"))
    plt.close(fig)


def plot_deadman(cfg: SafetyConfig) -> None:
    t = np.linspace(0.0, 1.8, 360)
    cmd = np.where(t < 0.2, 0.5, 0.0)
    out = np.where(t < 0.2 + cfg.teleop_timeout, 0.5, 0.0)
    fig, ax = plt.subplots(figsize=(6.4, 3.2))
    ax.plot(t, cmd, lw=2, ls="--", label="Last browser command (vx)")
    ax.plot(t, out, lw=2.2, color="#ef4444", label="Controller active velocity")
    ax.axvline(0.2, color="#64748b", ls=":", label="Link drop / key release (t=0.2s)")
    ax.axvline(0.2 + cfg.teleop_timeout, color="#f59e0b", ls="-.", label=f"Dead-man StopMove ({cfg.teleop_timeout}s)")
    for k in range(1, cfg.max_stop_attempts):
        ax.axvline(0.2 + cfg.teleop_timeout + k * cfg.stop_retry_period, color="#94a3b8", ls=":", alpha=0.7)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Linear speed vx (m/s)")
    ax.set_title("Dead-man Velocity Watchdog & Confirmed StopMove Retries (REQ-010)")
    ax.legend(fontsize=8, loc="upper right")
    save(fig, "tuning_deadman")


def plot_joystick(cfg: SafetyConfig) -> None:
    x = np.linspace(-1.0, 1.0, 401)
    y = np.array([shape_joystick(float(v), cfg.joystick_deadzone, cfg.joystick_expo) for v in x])
    fig, ax = plt.subplots(figsize=(5.2, 3.4))
    ax.plot(x, y, lw=2.2, color="#2563eb", label=f"Shaped (dz={cfg.joystick_deadzone:.2f}, expo={cfg.joystick_expo:.1f})")
    ax.plot(x, x, lw=1.0, ls=":", color="#64748b", label="Linear 1:1")
    ax.axvspan(-cfg.joystick_deadzone, cfg.joystick_deadzone, color="#94a3b8", alpha=0.2, label="Dead zone")
    ax.set_xlabel("Normalized thumb deflection")
    ax.set_ylabel("Fraction of max velocity")
    ax.set_title("Touch Joystick Dead Zone & Expo Response (REQ-010, REQ-014)")
    ax.legend(fontsize=8)
    save(fig, "tuning_joystick")


def plot_hysteresis(cfg: SafetyConfig) -> None:
    t = np.linspace(0, 10, 200)
    temp = 48 + 30 * np.sin(t * 0.45) ** 2
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(8.0, 3.3))
    ax1.plot(t, temp, lw=2, color="#ef4444", label="Winding temp (C)")
    ax1.axhline(cfg.motor_warn_temp, color="#f59e0b", ls="--", label=f"Warn {cfg.motor_warn_temp} C")
    ax1.axhline(cfg.motor_warn_temp - cfg.motor_temp_hyst, color="#f59e0b", ls=":", label=f"Clear {cfg.motor_warn_temp - cfg.motor_temp_hyst} C")
    ax1.axhline(cfg.motor_hot_temp, color="#b91c1c", ls="--", label=f"Critical {cfg.motor_hot_temp} C")
    ax1.set_title("Motor Thermal Hysteresis (REQ-011)")
    ax1.set_xlabel("Time (min)")
    ax1.set_ylabel("Temp (C)")
    ax1.legend(fontsize=7.5)

    soc = 26 - 1.8 * t
    ax2.plot(t, soc, lw=2, color="#16a34a", label="18S Pack SoC (%)")
    ax2.axhline(cfg.batt_warn_pct, color="#f59e0b", ls="--", label=f"Low {cfg.batt_warn_pct}%")
    ax2.axhline(cfg.batt_warn_pct + cfg.batt_hyst_pct, color="#f59e0b", ls=":", label=f"Clear {cfg.batt_warn_pct + cfg.batt_hyst_pct}%")
    ax2.axhline(cfg.batt_crit_pct, color="#dc2626", ls="--", label=f"Critical {cfg.batt_crit_pct}%")
    ax2.set_title("BMS SoC Hysteresis (REQ-011)")
    ax2.set_xlabel("Time (min)")
    ax2.set_ylabel("SoC (%)")
    ax2.legend(fontsize=7.5)
    save(fig, "tuning_hysteresis")


def plot_bandwidth() -> None:
    rates = np.array([12, 50, 100, 250, 500])
    payload_kb = 8.5  # ~8.5 kB JSON payload per full 31-DoF + BMS + IMU snapshot
    bw_kbps = rates * payload_kb
    fig, ax = plt.subplots(figsize=(6.0, 3.2))
    bars = ax.bar([f"{r} Hz" for r in rates], bw_kbps, color=["#22c55e", "#38bdf8", "#f59e0b", "#fb7185", "#ef4444"])
    ax.axhline(120, color="#16a34a", ls="--", label="REQ-001 budget (120 kB/s)")
    for b, v in zip(bars, bw_kbps):
        ax.text(b.get_x() + b.get_width() / 2, v + 80, f"{v:.0f} kB/s", ha="center", fontsize=8)
    ax.set_ylabel("Telemetry bandwidth per client (kB/s)")
    ax.set_title("WebSocket/SSE Throttling: 12 Hz Target vs Raw 500 Hz DDS (REQ-001)")
    ax.legend(fontsize=8)
    save(fig, "tuning_bandwidth")


def main() -> None:
    os.makedirs(OUT, exist_ok=True)
    cfg = SafetyConfig()
    plot_deadman(cfg)
    plot_joystick(cfg)
    plot_hysteresis(cfg)
    plot_bandwidth()
    md = "\n".join([
        "# Tuning Values & Parameter Rationale",
        "",
        f"- **Velocity limits:** `max_vx={cfg.max_vx} m/s`, `max_vy={cfg.max_vy} m/s`, `max_omega={cfg.max_omega} rad/s` (REQ-010).",
        f"- **Dead-man watchdog:** `teleop_timeout={cfg.teleop_timeout} s`, `stop_retry_period={cfg.stop_retry_period} s`, `max_stop_attempts={cfg.max_stop_attempts}`.",
        f"- **Touch joystick:** dead zone `{cfg.joystick_deadzone * 100:.0f}%`, expo `{cfg.joystick_expo}` for fine low-speed step control (REQ-010, REQ-014).",
        f"- **Thermal alerts:** warn `{cfg.motor_warn_temp} C`, critical `{cfg.motor_hot_temp} C`, hysteresis `{cfg.motor_temp_hyst} C` (REQ-011).",
        f"- **BMS alerts:** warn `{cfg.batt_warn_pct}%`, critical `{cfg.batt_crit_pct}%`, hysteresis `{cfg.batt_hyst_pct}%`, cell delta warn `{cfg.cell_delta_warn_mv} mV` (REQ-011).",
        "- **Stream throttling:** 500 Hz DDS -> `12 Hz` web stream (`~102 kB/s`, inside `120 kB/s` budget, REQ-001).",
        "",
        "![Dead-man watchdog](tuning_deadman.svg)",
        "",
        "![Joystick response](tuning_joystick.svg)",
        "",
        "![Thermal and BMS hysteresis](tuning_hysteresis.svg)",
        "",
        "![Stream bandwidth](tuning_bandwidth.svg)",
        "",
    ])
    open(os.path.join(OUT, "TUNING.md"), "w", encoding="utf-8").write(md)
    print("tuning plots ->", OUT)


if __name__ == "__main__":
    main()
