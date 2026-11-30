#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PYTHON="/home/unitree/anaconda3/envs/unitree/bin/python"

PORT="${PORT:-8084}"
IFACE="${IFACE:-eth0}"

# On cold boot, wait briefly for the DDS network interface to obtain an IPv4 address
for _ in $(seq 1 20); do
    if ip -4 addr show dev "$IFACE" 2>/dev/null | grep -q "inet "; then
        break
    fi
    sleep 1
done

cd "$DIR"
exec "$PYTHON" -u dashboard_3d.py --robot h2 --interface "$IFACE" --port "$PORT" "$@"
