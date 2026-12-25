#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build phase: fetch the vendor SDK and the YOLO weights, create the two
# package-owned Python envs (skill runtime and YOLO inference), run rbnx
# codegen with the runtime interpreter, then compile- and import-check.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
BUILD="$PKG/rbnx-build"
VENV="$BUILD/venv"
YOLO_VENV="$BUILD/yolo-venv"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
  echo "[cube_grasp] clean: removing $BUILD"
  rm -rf "$BUILD"
fi
if ! command -v uv >/dev/null 2>&1; then
  echo "[cube_grasp] error: 'uv' not found on PATH. Install: https://docs.astral.sh/uv/getting-started/installation/" >&2
  exit 1
fi
# The SDK ships only as a cp310 aarch64 wheel, so nothing below can work elsewhere.
BASE_PYTHON="${CUBE_GRASP_PYTHON:-python3.10}"
if [[ "$(uname -m)" != "aarch64" ]] || ! "$BASE_PYTHON" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 10))' 2>/dev/null; then
  echo "[cube_grasp] error: the BeingBeyond D1 EDU SDK needs an aarch64 host and Python 3.10." >&2
  exit 1
fi
# Hand uv the interpreter that was just checked, not a name it may resolve differently.
BASE_PYTHON="$(command -v "$BASE_PYTHON")"

bash "$PKG/scripts/fetch_sdk.sh"
SDK="$BUILD/sdk"

uv venv --allow-existing --python "$BASE_PYTHON" "$VENV"
ROBONIX_API="$(rbnx path robonix-api)"
# The SDK declares version ranges only; its lock file pins the versions the vendor verified.
uv pip install --python "$VENV/bin/python" --quiet \
  -r "$SDK/requirements-jetson-py310.lock.txt" \
  "$SDK/beingbeyond_d1_edu_sdk-0.2.0-cp310-cp310-linux_aarch64.whl" \
  "$ROBONIX_API" -r "$PKG/requirements.txt"

RBNX_CODEGEN_PYTHON="$VENV/bin/python" PATH="$VENV/bin:$PATH" rbnx codegen -p "$PKG" --mcp
"$VENV/bin/python" -m compileall -q "$PKG/cube_grasp" "$PKG/core"
"$VENV/bin/python" -c 'import robonix_api, numpy, scipy.spatial.transform, cv2; from beingbeyond_d1_edu_sdk.urdf_path import get_default_urdf_path'

bash "$PKG/scripts/fetch_assets.sh"

# YOLO inference env. It is not built when the operator points D1_YOLO_PYTHON
# at an existing interpreter. A failure here does not fail the build: the skill
# still registers, and the detector reports the missing env at first use.
if [[ -n "${D1_YOLO_PYTHON:-}" ]]; then
  echo "[cube_grasp] using D1_YOLO_PYTHON=$D1_YOLO_PYTHON; the packaged YOLO env is not built"
else
  if uv venv --allow-existing --python "$BASE_PYTHON" "$YOLO_VENV" \
     && uv pip install --python "$YOLO_VENV/bin/python" --quiet -r "$PKG/requirements-yolo.txt"; then
    "$YOLO_VENV/bin/python" -c 'import torch, torchvision, ultralytics; print(f"[cube_grasp] YOLO env ready: torch {torch.__version__}, CUDA available: {torch.cuda.is_available()}")'
  else
    rm -rf "$YOLO_VENV"
    echo "[cube_grasp] WARNING: could not create the YOLO inference env (torch is pinned to the JetPack 6 / CUDA 12.6 build)." >&2
    echo "  Detection stays unavailable until you install ultralytics in a Python 3.10 env and point D1_YOLO_PYTHON at its python." >&2
  fi
fi
echo "[cube_grasp] build done"
