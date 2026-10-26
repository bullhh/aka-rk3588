#!/bin/sh
# Run the prebuilt single-guest robot program without invoking a compiler.
set -eu
if [ "$#" -gt 2 ]; then
    echo "Usage: $0 [feetech_device] [camera_index]" >&2
    exit 2
fi
SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$SCRIPT_DIR"
FEETECH_DEV=${1:-${FEETECH_DEV:-auto}}
UVC_INDEX=${2:-${UVC_INDEX:-0}}
exec env LD_LIBRARY_PATH="${SCRIPT_DIR}/lib:${LD_LIBRARY_PATH:-}" \
    RKNN_CORE_MASK="${RKNN_CORE_MASK:-0}" \
    "${SCRIPT_DIR}/bin/tennis" "${SCRIPT_DIR}/models/tennis.rknn" \
    "$FEETECH_DEV" "$UVC_INDEX" "$FEETECH_DEV" lekiwi
