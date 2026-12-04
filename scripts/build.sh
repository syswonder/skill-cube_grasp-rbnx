#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export RBNX_CODEGEN_PYTHON="${D1_EDU_PYTHON:-$HOME/d1_edu_deploy/venv-py310/bin/python}"
export PATH="$HOME/.cargo/bin:$PATH"
rbnx codegen -p "$PWD" --mcp
