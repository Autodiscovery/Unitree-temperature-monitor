#!/usr/bin/env bash
# One-command launcher: Gazebo Harmonic 31-DoF H2 + ROS 2 Real-API Bridge + Dashboard
set -e

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO_ROOT"

ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"
PORT="${PORT:-8084}"
PYTHON_BIN="${PYTHON_BIN:-/usr/bin/python3}"
SIM_ONLY=0
if [[ "${1:-}" == "--sim-only" ]]; then
  SIM_ONLY=1
fi

# Clear broken CycloneDDS XML path if exported by another workspace
if [[ -n "${CYCLONEDDS_URI:-}" && "${CYCLONEDDS_URI}" == file://* ]]; then
  CFG_PATH="${CYCLONEDDS_URI#file://}"
  if [[ ! -f "$CFG_PATH" ]]; then
    echo "[launch_h2_gazebo] WARN: unsetting missing CYCLONEDDS_URI ($CFG_PATH)" >&2
    unset CYCLONEDDS_URI
  fi
fi

"$PYTHON_BIN" -m h2_monitor.gazebo_sdf

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do
    kill "$p" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[launch_h2_gazebo] Starting Gazebo Harmonic (sim/gazebo/h2_world.sdf)..."
gz sim -r "$REPO_ROOT/sim/gazebo/h2_world.sdf" &
PIDS+=("$!")

echo "[launch_h2_gazebo] Starting H2 Mock ROS 2 + Gazebo Bridge (domain=$ROS_DOMAIN)..."
"$PYTHON_BIN" -m h2_monitor.mock_ros2_robot --domain "$ROS_DOMAIN" --rate 30 --gazebo &
PIDS+=("$!")

if [[ "$SIM_ONLY" -eq 0 ]]; then
  echo "[launch_h2_gazebo] Starting Unitree H2 Dashboard on http://localhost:$PORT ..."
  "$PYTHON_BIN" dashboard_3d.py --robot h2 --transport ros2 --domain "$ROS_DOMAIN" --port "$PORT" &
  PIDS+=("$!")
else
  echo "[launch_h2_gazebo] --sim-only active. Start dashboard separately with:"
  echo "  unset CYCLONEDDS_URI && $PYTHON_BIN dashboard_3d.py --robot h2 --transport ros2 --domain $ROS_DOMAIN --port $PORT"
fi

wait
