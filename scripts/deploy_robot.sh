#!/usr/bin/env bash
# Safe developer deployment from local repo to a Unitree G1 host.
# Preserves runtime/library (maps), verifies walking is OFF before restarting.
set -euo pipefail

REPO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:-unitree@192.168.0.108}"
REMOTE_DIR="${REMOTE_DIR:-/home/unitree/HongTu-web}"
SSH_KEY="${SSH_KEY:-$HOME/.ssh/id_ed25519_unitree}"

SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=8)
if [ -f "$SSH_KEY" ]; then
  SSH_OPTS+=(-i "$SSH_KEY" -o IdentitiesOnly=yes)
fi

echo "=== [1/5] Local verification before deploy ==="
(cd "$REPO_DIR" && python3 -m unittest discover -s tests -p 'test_*.py')
(cd "$REPO_DIR" && node tests/test_3d.js && node tests/test_frontend.js --3d --manager && node tests/test_heartbeat_worker.js)
(cd "$REPO_DIR" && python3 tests/local_http_smoke.py)

echo "=== [2/5] Remote pre-check: ensure walking is OFF & snapshot library hash ==="
TS="$(date +%Y%m%d-%H%M%S)"
HASH_BEFORE="$(ssh "${SSH_OPTS[@]}" "$TARGET" "bash -s" "$REMOTE_DIR" "$TS" <<'EOF'
set -euo pipefail
LIVE="$1"
TS="$2"
PRE="$(curl -fsS http://127.0.0.1:8088/api/state || true)"
if [ -n "$PRE" ]; then
  python3 - "$PRE" <<'PY'
import json, sys
st = json.loads(sys.argv[1])
ctrl = st.get("control") or {}
if ctrl.get("enabled") or ctrl.get("active_goal"):
    print("ABORT: robot walking is armed or active goal running!", file=sys.stderr)
    sys.exit(2)
PY
fi
tar -C "$(dirname "$LIVE")" --exclude="$(basename "$LIVE")/runtime" --exclude="*/__pycache__" -czf "${LIVE}-before-deploy-${TS}.tgz" "$(basename "$LIVE")"
if [ -d "$LIVE/runtime/library" ]; then
  (cd "$LIVE/runtime/library" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum | awk '{print $1}')
else
  echo "NO_LIBRARY"
fi
EOF
)"
echo "HASH_BEFORE=$HASH_BEFORE"

echo "=== [3/5] Syncing code to ${TARGET}:${REMOTE_DIR} (excluding runtime/ & .git/) ==="
rsync -az \
  --exclude=".git/" \
  --exclude="runtime/" \
  --exclude="__pycache__/" \
  --exclude="*.pyc" \
  --exclude=".DS_Store" \
  --exclude="._*" \
  --exclude="*.MOV" \
  --exclude="*.mov" \
  --exclude="*.mp4" \
  --exclude="ros_ws/build/" \
  --exclude="ros_ws/devel/" \
  --exclude="ros_ws/logs/" \
  --exclude=".venv-sdk/" \
  --exclude="tools/probe_factory_navigation.py" \
  --exclude="tools/watch_app_baseline.py" \
  -e "ssh ${SSH_OPTS[*]}" \
  "$REPO_DIR/" \
  "${TARGET}:${REMOTE_DIR}/"

echo "=== [4/5] Verify runtime/library integrity & restart hongtu-web.service ==="
ssh "${SSH_OPTS[@]}" "$TARGET" "bash -s" "$REMOTE_DIR" "$HASH_BEFORE" <<'EOF'
set -euo pipefail
LIVE="$1"
HASH_BEFORE="$2"
chmod +x "$LIVE/start.sh" "$LIVE/server.py" "$LIVE/safe_controller.py" "$LIVE/scripts/install_robot.sh" "$LIVE/scripts/deploy_robot.sh"
if [ "$HASH_BEFORE" != "NO_LIBRARY" ]; then
  HASH_AFTER="$(cd "$LIVE/runtime/library" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum | awk '{print $1}')"
  if [ "$HASH_BEFORE" != "$HASH_AFTER" ]; then
    echo "CRITICAL: runtime/library hash mismatch!" >&2
    exit 3
  fi
  echo "HASH_VERIFIED=$HASH_AFTER"
fi
systemctl --user restart hongtu-web.service
for _ in $(seq 1 30); do
  if curl -fsS http://127.0.0.1:8088/api/state >/dev/null 2>&1; then
    echo "SERVICE_READY=1"
    exit 0
  fi
  sleep 0.5
done
echo "ERROR: hongtu-web.service did not come up in time" >&2
exit 4
EOF

echo "=== [5/5] Deploy complete (walking remains OFF) ==="
