#!/usr/bin/env bash
# Headless Gazebo smoke: launch sim, wait for /clock, then shut down.
# Expects ROS 2 Jazzy + workspace already sourced.

set -euo pipefail

TIMEOUT_SEC="${SMOKE_TIMEOUT_SEC:-90}"
CLOCK_WAIT_SEC="${SMOKE_CLOCK_WAIT_SEC:-60}"

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "ROS_DISTRO unset; source /opt/ros/jazzy/setup.bash first" >&2
  exit 1
fi

LOG="$(mktemp -t mycobot_smoke.XXXXXX.log)"
cleanup() {
  if [[ -n "${LAUNCH_PID:-}" ]] && kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    kill "${LAUNCH_PID}" 2>/dev/null || true
    wait "${LAUNCH_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

echo "Starting headless gazebo_sim.launch.py (timeout ${TIMEOUT_SEC}s)..."
set +e
timeout "${TIMEOUT_SEC}" ros2 launch mycobot_280jn_sim gazebo_sim.launch.py \
  headless:=true \
  >"${LOG}" 2>&1 &
LAUNCH_PID=$!
set -e

deadline=$((SECONDS + CLOCK_WAIT_SEC))
got_clock=0
while (( SECONDS < deadline )); do
  if ros2 topic list 2>/dev/null | grep -qx '/clock'; then
    # Prefer a real message; fall back to topic existence if hz is slow.
    if timeout 5 ros2 topic echo /clock --once >/dev/null 2>&1; then
      got_clock=1
      break
    fi
  fi
  if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    wait "${LAUNCH_PID}" || true
    echo "Launch exited early; last log lines:" >&2
    tail -n 80 "${LOG}" >&2 || true
    exit 1
  fi
  sleep 2
done

if [[ "${got_clock}" -ne 1 ]]; then
  echo "Timed out waiting for /clock; last log lines:" >&2
  tail -n 120 "${LOG}" >&2 || true
  exit 1
fi

echo "Smoke OK: /clock is publishing under headless Gazebo."
exit 0
