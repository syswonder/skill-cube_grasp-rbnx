#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
exec "${D1_EDU_PYTHON:-$HOME/miniconda3/envs/d1_edu_env/bin/python3}" -B -m cube_grasp.main
