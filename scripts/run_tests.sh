#!/usr/bin/env bash
set -euo pipefail

MODE="${1:-all}"

RUST_PKGS=(
  rmf_path_server
  rmf_plan_executor
  rmf_nav2_traffic
)

INTEGRATION_PKGS=(
  rmf_path_server_test
  rmf_reservation_tests
  rmf_path_server_demo
  demo_world
)

usage() {
  echo "Usage: $0 [rust|integration|all]" >&2
  exit 2
}

case "$MODE" in
  rust|integration|all) ;;
  *) usage ;;
esac

if [ ! -f install/setup.bash ]; then
  echo "Error: install/setup.bash not found. Run 'pixi run build' first." >&2
  exit 1
fi

ZENOH_PID=""
ZENOH_LOG=""
CLEANUP_ZENOH_LOG=0

cleanup() {
  if [ -n "$ZENOH_PID" ]; then
    kill "$ZENOH_PID" 2>/dev/null || true
    wait "$ZENOH_PID" 2>/dev/null || true
  fi
  if [ "$CLEANUP_ZENOH_LOG" -eq 1 ] && [ -n "$ZENOH_LOG" ]; then
    rm -f "$ZENOH_LOG"
  fi
}
trap cleanup EXIT

zenoh_is_listening() {
  python3 - <<'PY'
import socket, sys
for host in ("127.0.0.1", "::1"):
    try:
        with socket.create_connection((host, 7447), timeout=0.2):
            sys.exit(0)
    except OSError:
        continue
sys.exit(1)
PY
}

ensure_zenoh_router() {
  if [ "${RMW_IMPLEMENTATION:-}" != "rmw_zenoh_cpp" ]; then
    return 0
  fi

  if zenoh_is_listening 2>/dev/null; then
    return 0
  fi

  if [ -n "${ZENOH_LOG_FILE:-}" ]; then
    mkdir -p "$(dirname "$ZENOH_LOG_FILE")"
    ZENOH_LOG="$ZENOH_LOG_FILE"
    CLEANUP_ZENOH_LOG=0
  else
    ZENOH_LOG="$(mktemp -t rmw_zenohd.XXXXXX.log)"
    CLEANUP_ZENOH_LOG=1
  fi

  local zenoh_prefix zenoh_bin
  zenoh_prefix="$(ros2 pkg prefix rmw_zenoh_cpp)"
  zenoh_bin="${zenoh_prefix}/lib/rmw_zenoh_cpp/rmw_zenohd"
  if [ ! -x "$zenoh_bin" ]; then
    echo "Error: rmw_zenohd executable not found at ${zenoh_bin}" >&2
    exit 1
  fi

  "$zenoh_bin" >"$ZENOH_LOG" 2>&1 &
  ZENOH_PID=$!

  python3 - "$ZENOH_PID" "$ZENOH_LOG" <<'PY'
import os, socket, sys, time

pid = int(sys.argv[1])
log_path = sys.argv[2]

def dump_log(reason: str) -> None:
    try:
        with open(log_path, "r", errors="replace") as f:
            contents = f.read().strip()
    except OSError as exc:
        contents = f"<unable to read {log_path}: {exc}>"
    sys.stderr.write(f"{reason}\n--- rmw_zenohd log ({log_path}) ---\n{contents}\n")

def process_exited(target_pid: int) -> bool:
    try:
        os.kill(target_pid, 0)
    except ProcessLookupError:
        return True
    except PermissionError:
        return False
    # Backgrounded children remain zombies until waited on by bash;
    # os.kill(pid, 0) still succeeds on zombies, so check /proc/<pid>/status.
    try:
        with open(f"/proc/{target_pid}/status", "r", errors="replace") as f:
            for line in f:
                if line.startswith("State:"):
                    return "\tZ" in line or " Z " in line
    except OSError:
        return True
    return False

for _ in range(50):
    if process_exited(pid):
        dump_log(f"Error: rmw_zenohd (PID {pid}) exited before opening port 7447.")
        sys.exit(1)
    for host in ("127.0.0.1", "::1"):
        try:
            with socket.create_connection((host, 7447), timeout=0.2):
                sys.exit(0)
        except OSError:
            continue
    time.sleep(0.2)

dump_log("Error: Timed out waiting for rmw_zenohd on port 7447.")
sys.exit(1)
PY
}

run_rust_tests() {
  colcon test \
    --executor sequential \
    --return-code-on-test-failure \
    --packages-select "${RUST_PKGS[@]}" \
    --event-handlers console_direct+
}

run_integration_tests() {
  # ROS 2 setup scripts can reference unset variables; temporarily disable nounset.
  set +u
  # shellcheck disable=SC1091
  source install/setup.bash
  set -u
  colcon test \
    --executor sequential \
    --return-code-on-test-failure \
    --packages-select "${INTEGRATION_PKGS[@]}" \
    --event-handlers console_direct+
}

ensure_zenoh_router

case "$MODE" in
  rust)
    run_rust_tests
    ;;
  integration)
    run_integration_tests
    ;;
  all)
    TEST_RC=0
    run_rust_tests || TEST_RC=$?
    run_integration_tests || TEST_RC=$?
    colcon test-result --all || TEST_RC=$?
    exit "$TEST_RC"
    ;;
esac
