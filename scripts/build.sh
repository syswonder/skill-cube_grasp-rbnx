#!/usr/bin/env bash
# Build phase: locate the deployment Python env, ensure the YOLO weights are
# present (release download), then run rbnx codegen (--mcp).
# Dependency installation lives in the deployment repo robot-beingbeyond-d1_edu
# (see its README "Environment setup"). The YOLO inference env (ultralytics)
# is separate and optional at build time — see models/README.md.
set -euo pipefail
PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
PYTHON="${D1_EDU_PYTHON:-$HOME/miniconda3/envs/d1_edu_env/bin/python3}"
if [[ ! -x "$PYTHON" ]]; then
  echo "[cube_grasp] Python env not found at $PYTHON" >&2
  echo "  Set D1_EDU_PYTHON=<python> to an env with the deployment repo requirements installed, or create it:" >&2
  echo "    git clone https://github.com/syswonder/robot-beingbeyond-d1_edu" >&2
  echo "    see https://github.com/syswonder/robot-beingbeyond-d1_edu README 'Environment setup'" >&2
  exit 1
fi
RBNX="${RBNX_BIN:-$HOME/.cargo/bin/rbnx}"
[[ -x "$RBNX" ]] || { echo "[cube_grasp] rbnx binary not found; set RBNX_BIN" >&2; exit 1; }
export RBNX_CODEGEN_PYTHON="$PYTHON"
export PATH="$(dirname "$PYTHON"):$(dirname "$RBNX"):$PATH"
cd "$PKG_ROOT"

# YOLO OBB weights ship via the GitHub release, never in git (113 MB > the
# 100 MB push limit). Download once, verify SHA256 (after download and for
# pre-existing files alike).
WEIGHTS="$PKG_ROOT/models/best.pt"
EXPECTED_SHA256="fd5b27fea999a515610f844f2a24ec98801101d087ab83fe85ce830d0bf94d73"
WEIGHTS_URL="${D1_YOLO_WEIGHTS_URL:-https://github.com/syswonder/skill-cube_grasp-rbnx/releases/download/weights-v1/best.pt}"
if [[ ! -s "$WEIGHTS" ]]; then
  echo "[cube_grasp] downloading YOLO weights (~113 MB) from $WEIGHTS_URL"
  curl -fL --retry 3 -o "$WEIGHTS" "$WEIGHTS_URL"
fi
ACTUAL_SHA256="$(sha256sum "$WEIGHTS" | cut -d' ' -f1)"
[[ "$ACTUAL_SHA256" == "$EXPECTED_SHA256" ]] || {
  echo "[cube_grasp] YOLO weights checksum mismatch: expected $EXPECTED_SHA256, got $ACTUAL_SHA256" >&2
  echo "  delete $WEIGHTS and re-run, or set D1_YOLO_WEIGHTS_URL to the release asset you intend to use" >&2
  exit 1
}

rbnx codegen -p "$PKG_ROOT" --mcp
echo "[cube_grasp] build done"
