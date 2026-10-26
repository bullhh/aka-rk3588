#!/bin/sh
# Test the prebuilt camera/NPU path without initializing robot actuators.
set -eu
if [ "$#" -gt 1 ]; then
    echo "Usage: $0 [camera_index]" >&2
    exit 2
fi
SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$SCRIPT_DIR"
exec env LD_LIBRARY_PATH="${SCRIPT_DIR}/lib:${LD_LIBRARY_PATH:-}" \
    RKNN_CORE_MASK="${RKNN_CORE_MASK:-0}" \
    "${SCRIPT_DIR}/bin/tennis" test-yolo "${SCRIPT_DIR}/models/tennis.rknn" \
    "${1:-${UVC_INDEX:-0}}"
