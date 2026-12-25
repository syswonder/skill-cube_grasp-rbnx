#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Fetch the YOLO OBB cube-detection weights from Robonix Hub into
# rbnx-build/assets/best.pt. The 113 MB weight file is hosted as the Hub
# `ai_weights` asset beingbeyond-d1-edu-cube-yolo v1 (file
# beingbeyond-d1-edu-cube-yolo-v1.pt) and is not committed to this
# repository. It is verified by SHA-256 before use.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
CACHE="$CACHE_DIR/beingbeyond-d1-edu-cube-yolo"
DEST="$PKG/rbnx-build/assets/best.pt"
FILE="beingbeyond-d1-edu-cube-yolo-v1.pt"
SHA256="fd5b27fea999a515610f844f2a24ec98801101d087ab83fe85ce830d0bf94d73"
URL="https://hub.robonix.cn/download/robot-assets/ai_weights/beingbeyond-d1-edu-cube-yolo/v1/$FILE"

log() { echo "[cube_grasp/assets] $*"; }
die() { echo "[cube_grasp/assets] ERR: $*" >&2; exit 2; }

command -v curl >/dev/null 2>&1 || die "curl is required to download the weights"
command -v sha256sum >/dev/null 2>&1 || die "sha256sum is required to verify the weights"

mkdir -p "$CACHE" "$(dirname "$DEST")"

verified() { printf '%s  %s\n' "$SHA256" "$1" | sha256sum -c - >/dev/null 2>&1; }

if ! verified "$CACHE/$FILE"; then
  log "downloading $URL"
  tmp="$(mktemp "$CACHE/.download.XXXXXX")"
  trap 'rm -f "$tmp"' EXIT
  curl -fL --retry 3 --connect-timeout 15 -o "$tmp" "$URL" || die "download failed: $URL"
  verified "$tmp" || die "SHA-256 mismatch for $FILE"
  mv -f "$tmp" "$CACHE/$FILE"
  trap - EXIT
fi

if ! verified "$DEST"; then
  cp -f "$CACHE/$FILE" "$DEST"
fi
log "weights ready at $DEST"
