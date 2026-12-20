#!/usr/bin/env bash
# One-command setup for a Unitree G1 (Ubuntu 20.04 + ROS Noetic) from this monorepo.
# Safe by design: never enables robot walking or dispatches motion commands.
set -euo pipefail

REPO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PORT="${PORT:-8088}"
SKIP_ROS_BUILD="${SKIP_ROS_BUILD:-0}"
SKIP_SDK_VENV="${SKIP_SDK_VENV:-0}"
SKIP_TESTS="${SKIP_TESTS:-0}"
INSTALL_APT="${INSTALL_APT:-0}"

for arg in "$@"; do
  case "$arg" in
    --apt) INSTALL_APT=1 ;;
    --skip-ros-build) SKIP_ROS_BUILD=1 ;;
    --skip-sdk-venv) SKIP_SDK_VENV=1 ;;
    --skip-tests) SKIP_TESTS=1 ;;
    --help|-h)
      echo "Usage: $0 [--apt] [--skip-ros-build] [--skip-sdk-venv] [--skip-tests]"
      exit 0
      ;;
    *) echo "Unknown option: $arg" >&2; exit 2 ;;
  esac
done

echo "=== [1/6] Checking ROS Noetic environment ==="
if [ ! -f /opt/ros/noetic/setup.bash ]; then
  echo "ERROR: /opt/ros/noetic/setup.bash not found. Install ROS Noetic first." >&2
  exit 1
fi

if [ "$INSTALL_APT" = "1" ]; then
  echo "Installing ROS dependencies (octomap-server, python3-venv, python3-yaml, python3-pil)..."
  sudo apt-get update
  sudo apt-get install -y ros-noetic-octomap-server python3-venv python3-yaml python3-pil
fi

echo "=== [2/6] Setting up Unitree SDK Python environment (.venv-sdk) ==="
if [ "$SKIP_SDK_VENV" != "1" ]; then
  if [ ! -x "$REPO_DIR/.venv-sdk/bin/python" ]; then
    python3 -m venv --system-site-packages "$REPO_DIR/.venv-sdk"
  fi
  if ! "$REPO_DIR/.venv-sdk/bin/python" -c "import unitree_sdk2py" >/dev/null 2>&1; then
    "$REPO_DIR/.venv-sdk/bin/pip" install --no-build-isolation -e "$REPO_DIR/third_party/unitree_sdk2_python"
  fi
  echo "SDK Python ready: $REPO_DIR/.venv-sdk/bin/python"
fi

echo "=== [3/6] Building integrated ROS Noetic workspace (ros_ws) ==="
if [ "$SKIP_ROS_BUILD" != "1" ]; then
  set +u
  source /opt/ros/noetic/setup.bash
  set -u
  mkdir -p "$REPO_DIR/ros_ws/src/fastlio2/PCD"
  if [ ! -e "$REPO_DIR/ros_ws/src/CMakeLists.txt" ]; then
    (cd "$REPO_DIR/ros_ws/src" && catkin_init_workspace)
  fi
  catkin_make -C "$REPO_DIR/ros_ws" -j2 -l2
  echo "ROS workspace compiled: $REPO_DIR/ros_ws/devel/setup.bash"
fi

echo "=== [4/6] Installing systemd user service (hongtu-web.service) ==="
chmod +x "$REPO_DIR/start.sh" "$REPO_DIR/server.py" "$REPO_DIR/safe_controller.py"
mkdir -p "$HOME/.config/systemd/user" "$REPO_DIR/runtime/library" "$REPO_DIR/runtime/diagnostics" "$REPO_DIR/runtime/logs"
cat > "$HOME/.config/systemd/user/hongtu-web.service" <<EOF
[Unit]
Description=Unitree G1 Navigation Web Console
After=network.target

[Service]
Type=simple
ExecStart=${REPO_DIR}/start.sh --port ${PORT}
WorkingDirectory=${REPO_DIR}
Restart=on-failure
RestartSec=3
TimeoutStopSec=8
KillMode=control-group

[Install]
WantedBy=default.target
EOF

systemctl --user daemon-reload
systemctl --user enable hongtu-web.service
if command -v loginctl >/dev/null 2>&1; then
  loginctl enable-linger "$USER" 2>/dev/null || echo "Note: run 'sudo loginctl enable-linger $USER' to keep service alive after SSH logout."
fi

echo "=== [5/6] Running isolated verification suite (walking OFF, no motors) ==="
if [ "$SKIP_TESTS" != "1" ]; then
  (cd "$REPO_DIR" && python3 -m unittest discover -s tests -p 'test_*.py')
  (cd "$REPO_DIR" && python3 tools/replay_walk_gate.py)
  (cd "$REPO_DIR" && python3 tests/numeric_localization_smoke.py)
  (cd "$REPO_DIR" && python3 tests/local_http_smoke.py)
  set +u
  source /opt/ros/noetic/setup.bash
  if [ -f "$REPO_DIR/ros_ws/devel/setup.bash" ]; then
    source "$REPO_DIR/ros_ws/devel/setup.bash"
  elif [ -f "$HOME/HongTu/G1Nav2D/devel/setup.bash" ]; then
    source "$HOME/HongTu/G1Nav2D/devel/setup.bash"
  fi
  set -u
  (cd "$REPO_DIR" && ROS_MASTER_URI=http://127.0.0.1:11329 ROS_IP=127.0.0.1 python3 tests/ros_smoke.py --real-planner --sway --walking-sway)
fi

echo "=== [6/6] Starting hongtu-web.service ==="
systemctl --user restart hongtu-web.service
sleep 2
systemctl --user status hongtu-web.service --no-pager || true
echo ""
echo "DONE! Console listening on http://$(hostname -I | awk '{print $1}'):${PORT}/ (walking stays OFF by default)."
echo "Tip: check 'chronyc tracking' to verify LiDAR / board clock offset is < 0.05s."
