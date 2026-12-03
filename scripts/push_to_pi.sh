#!/bin/bash
# Copy this repo FROM YOUR MAC to the Pi over SSH. No GitHub login needed on the Pi.
#
#   bash scripts/push_to_pi.sh                 # copies to pi@turret.local:~/water-turret
#   bash scripts/push_to_pi.sh me@other.local  # different user / hostname
#
# It asks for the Pi's password. Run it again after any code change, then on the
# Pi rebuild the image:  docker compose -f docker/compose.yaml build
#
# Files are added and overwritten on the Pi, never deleted. turret.yaml edits
# made on the Pi get overwritten by the Mac's copy, so make config edits on the Mac.
set -euo pipefail

TARGET="${1:-pi@turret.local}"
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"

echo "Copying $REPO_DIR -> $TARGET:~/water-turret"
# COPYFILE_DISABLE stops macOS tar from adding ._ metadata files.
COPYFILE_DISABLE=1 tar -C "$REPO_DIR" -czf - \
    --exclude='./ros2_ws/build' --exclude='./ros2_ws/install' --exclude='./ros2_ws/log' \
    --exclude='__pycache__' --exclude='.pytest_cache' --exclude='.DS_Store' \
    . | ssh "$TARGET" 'mkdir -p ~/water-turret && tar -xzf - -C ~/water-turret 2>&1 | grep -v "Ignoring unknown extended header" || true'
echo "Done."
