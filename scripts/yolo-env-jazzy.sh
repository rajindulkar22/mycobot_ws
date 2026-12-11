#!/usr/bin/env bash
# Recreate ~/yolo_env for Python 3.12 inside the Jazzy container.
# Pins are recorded in requirements-yolo-jazzy.txt (no "pip install latest").

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REQ_FILE="${REQ_FILE:-${SCRIPT_DIR}/../requirements-yolo-jazzy.txt}"
YOLO_ENV="${YOLO_ENV:-/root/yolo_env}"
TORCH_INDEX_URL="${TORCH_INDEX_URL:-https://download.pytorch.org/whl/cpu}"
# Keep in sync with comments in requirements-yolo-jazzy.txt
TORCH_PIN="${TORCH_PIN:-torch==2.6.0 torchvision==0.21.0}"

python3 --version

rm -rf "${YOLO_ENV}"
python3 -m venv "${YOLO_ENV}"
# shellcheck disable=SC1091
source "${YOLO_ENV}/bin/activate"

pip install --upgrade "pip==25.0.1" "wheel==0.45.1"
pip install --no-cache-dir -r "${REQ_FILE}"
# CPU wheels are not always on PyPI for the pinned versions.
# shellcheck disable=SC2086
pip install --no-cache-dir ${TORCH_PIN} --index-url "${TORCH_INDEX_URL}"
# Keep OpenCV 4.x + numpy<2 (OpenCV 5 breaks cv_bridge conversions).
pip install --no-cache-dir --force-reinstall \
  "numpy==1.26.4" "opencv-python-headless==4.10.0.84"

echo ""
echo "YOLO venv ready at ${YOLO_ENV}"
python3 - <<'PY'
import cv2
import numpy
import torch
import ultralytics
print(f"numpy {numpy.__version__}")
print(f"opencv {cv2.__version__}")
print(f"torch {torch.__version__}")
print(f"ultralytics {ultralytics.__version__}")
PY
echo "Activate: source ${YOLO_ENV}/bin/activate"
