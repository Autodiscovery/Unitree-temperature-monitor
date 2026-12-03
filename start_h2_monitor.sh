#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ -n "${PYTHON_BIN:-}" && -x "${PYTHON_BIN}" ]]; then
    PYTHON="$PYTHON_BIN"
elif [[ -x "/home/unitree/anaconda3/envs/unitree/bin/python" ]]; then
    PYTHON="/home/unitree/anaconda3/envs/unitree/bin/python"
else
    PYTHON="$(command -v python3)"
fi

PORT="${PORT:-8084}"
IFACE="${IFACE:-eth0}"
TRANSPORT="${TRANSPORT:-sdk2}"
DOMAIN="${ROS_DOMAIN_ID:-0}"

# Unset broken CycloneDDS XML URI if exported by another workspace
if [[ -n "${CYCLONEDDS_URI:-}" && "${CYCLONEDDS_URI}" == file://* ]]; then
    CFG_PATH="${CYCLONEDDS_URI#file://}"
    if [[ ! -f "$CFG_PATH" ]]; then
        echo "[start_h2_monitor] WARN: unsetting missing CYCLONEDDS_URI ($CFG_PATH)" >&2
        unset CYCLONEDDS_URI
    fi
fi

# On cold boot, wait briefly for the DDS network interface to obtain an IPv4 address
for _ in $(seq 1 20); do
    if ip -4 addr show dev "$IFACE" 2>/dev/null | grep -q "inet "; then
        break
    fi
    sleep 1
done

cd "$DIR"
exec "$PYTHON" -u dashboard_3d.py --robot h2 --transport "$TRANSPORT" --interface "$IFACE" --domain "$DOMAIN" --port "$PORT" "$@"
