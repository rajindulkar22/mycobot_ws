#!/usr/bin/env bash
# Clone or update src/mycobot_ros2 to the commit pinned in mycobot_ros2.repos,
# then expose only the packages this workspace needs as sibling paths.
#
# Run from the workspace `src/` directory (this repository root) or set SRC_DIR.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="${SRC_DIR:-$(cd "${SCRIPT_DIR}/.." && pwd)}"
REPOS_FILE="${REPOS_FILE:-${SRC_DIR}/mycobot_ros2.repos}"
TARGET_DIR="${TARGET_DIR:-${SRC_DIR}/mycobot_ros2}"
REPO_URL="https://github.com/elephantrobotics/mycobot_ros2.git"
BRANCH="${MYCOBOT_ROS2_BRANCH:-humble}"

PINNED_COMMIT="$(python3 - <<'PY' "${REPOS_FILE}"
import sys
from pathlib import Path
text = Path(sys.argv[1]).read_text(encoding="utf-8")
commit = None
in_repo = False
for line in text.splitlines():
    stripped = line.strip()
    if stripped.startswith("mycobot_ros2:"):
        in_repo = True
        continue
    if in_repo and stripped.startswith("version:"):
        commit = stripped.split(":", 1)[1].strip()
        break
if not commit:
    raise SystemExit(f"Could not parse version from {sys.argv[1]}")
print(commit)
PY
)"

echo "Pinning mycobot_ros2 (${BRANCH}) to ${PINNED_COMMIT}"
echo "Target: ${TARGET_DIR}"

if [[ -d "${TARGET_DIR}/.git" ]]; then
  git -C "${TARGET_DIR}" fetch --depth 1 origin "${BRANCH}"
  git -C "${TARGET_DIR}" checkout --force --detach "origin/${BRANCH}"
else
  rm -rf "${TARGET_DIR}"
  git clone --branch "${BRANCH}" --single-branch --depth 1 \
    "${REPO_URL}" "${TARGET_DIR}"
fi

HEAD="$(git -C "${TARGET_DIR}" rev-parse HEAD)"
if [[ "${HEAD}" != "${PINNED_COMMIT}" ]]; then
  echo "Pinned commit ${PINNED_COMMIT} is not tip of ${BRANCH} (got ${HEAD})." >&2
  echo "Deepening history and checking out the pin..." >&2
  git -C "${TARGET_DIR}" fetch --deepen 200 origin "${BRANCH}" || true
  git -C "${TARGET_DIR}" fetch origin "${PINNED_COMMIT}" || \
    git -C "${TARGET_DIR}" fetch --unshallow origin || true
  git -C "${TARGET_DIR}" checkout --detach "${PINNED_COMMIT}"
  HEAD="$(git -C "${TARGET_DIR}" rev-parse HEAD)"
fi

if [[ "${HEAD}" != "${PINNED_COMMIT}" ]]; then
  echo "ERROR: expected ${PINNED_COMMIT}, got ${HEAD}" >&2
  exit 1
fi

# Prevent colcon from building every upstream demo package.
touch "${TARGET_DIR}/COLCON_IGNORE"

link_pkg() {
  local source="$1"
  local dest="$2"
  if [[ ! -d "${source}" ]]; then
    echo "ERROR: missing upstream package at ${source}" >&2
    exit 1
  fi
  ln -sfn "${source}" "${dest}"
  echo "Linked $(basename "${dest}") -> ${source}"
}

# Packages required by this simulation workspace (paths relative to pin).
link_pkg "${TARGET_DIR}/mycobot_description" \
  "${SRC_DIR}/mycobot_description"
link_pkg "${TARGET_DIR}/mycobot_280/mycobot_280jn" \
  "${SRC_DIR}/mycobot_280jn"
link_pkg "${TARGET_DIR}/mycobot_280/mycobot_interfaces" \
  "${SRC_DIR}/mycobot_interfaces"

echo "mycobot_ros2 ready at ${HEAD}"
