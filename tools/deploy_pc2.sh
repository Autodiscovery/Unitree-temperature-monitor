#!/usr/bin/env bash
# Rsync deployment helper for Unitree H2 3D Status & Command Console -> PC2 / Laptop
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
HOST="192.168.123.162"
USER_NAME="unitree"
DEST="~/Unitree-temperature-monitor"
RSYNC_DRY=""
CHECK_REMOTE=0

usage() {
  cat <<'EOF'
Usage: ./tools/deploy_pc2.sh [options]

Options:
  --host <ip>     Target robot/PC2 host or IP (default: 192.168.123.162)
  --user <user>   SSH username on target (default: unitree)
  --dest <path>   Destination path on target (default: ~/Unitree-temperature-monitor)
  --dry-run       Preview files rsync would transfer (rsync -avn), no writes
  --check         After sync (or alone with --dry-run), verify Python, deps, and iface on target
  -h, --help      Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host) HOST="$2"; shift 2 ;;
    --user) USER_NAME="$2"; shift 2 ;;
    --dest) DEST="$2"; shift 2 ;;
    --dry-run) RSYNC_DRY="-n"; shift ;;
    --check) CHECK_REMOTE=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage; exit 2 ;;
  esac
done

TARGET="${USER_NAME}@${HOST}"
echo "[deploy_pc2] Source : $REPO_ROOT/"
echo "[deploy_pc2] Target : $TARGET:$DEST"
[[ -n "$RSYNC_DRY" ]] && echo "[deploy_pc2] Mode   : DRY-RUN (preview only)"

rsync -avz $RSYNC_DRY --progress --delete \
  --exclude '.git/' \
  --exclude '.venv/' \
  --exclude '__pycache__/' \
  --exclude '.pytest_cache/' \
  --exclude 'background information/' \
  --exclude 'presentation/' \
  --exclude 'reports/' \
  --exclude '*.pptx' \
  --exclude '*.log' \
  --exclude '*.pid' \
  --exclude 'sim/gazebo/h2_world.sdf' \
  --exclude 'CLAUDE.md' \
  --exclude 'uv.lock' \
  "$REPO_ROOT/" "${TARGET}:${DEST}/"

if [[ "$CHECK_REMOTE" -eq 1 ]]; then
  echo "[deploy_pc2] Checking target Python & network environment via SSH..."
  ssh "$TARGET" "bash -lc '
    cd $DEST
    PY=\$(command -v /home/unitree/anaconda3/envs/unitree/bin/python || command -v python3)
    echo \"Target Python: \$PY\"
    \"\$PY\" tools/hw_preflight.py --interface eth0 --skip-dds
  '"
fi

cat <<EOF

[deploy_pc2] Next steps on ${TARGET}:
  1. Read-only hardware preflight (zero actuation):
     ssh ${TARGET} "cd ${DEST} && python3 tools/hw_preflight.py --interface eth0"
  2. Live DRY-RUN dashboard test (telemetry ON, zero hardware writes):
     ssh ${TARGET} "cd ${DEST} && ./start_h2_monitor.sh --dry-run"
     # Then open http://${HOST}:8084
  3. Live control launch (robot hoisted / safe floor clearance):
     ssh ${TARGET} "cd ${DEST} && ./start_h2_monitor.sh"
EOF
