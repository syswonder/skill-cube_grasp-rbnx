#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
exec "${D1_EDU_PYTHON:-$HOME/d1_edu_deploy/venv-py310/bin/python}" -B -m cube_grasp.main
