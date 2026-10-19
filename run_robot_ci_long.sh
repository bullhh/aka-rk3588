#!/bin/sh
# Run the same robot CI flow while collecting more than the normal two
# performance windows. This is a diagnostic entry point; it keeps the normal
# wheel/arm flow after the requested windows complete.

set -u

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
WINDOWS=${1:-5}
MIN_FPS=${2:-0}
MODEL_PATH=${MODEL_PATH:-${SCRIPT_DIR}/models/tennis.rknn}
FEETECH_DEV=${FEETECH_DEV:-auto}
UVC_INDEX=${UVC_INDEX:-0}

case "$WINDOWS" in
    ''|*[!0-9]*) echo "usage: $0 [windows>=2] [min_fps]" >&2; exit 2 ;;
esac
if [ "$WINDOWS" -lt 2 ] || [ "$WINDOWS" -gt 100 ]; then
    echo "windows must be between 2 and 100" >&2
    exit 2
fi

if [ ! -x "${SCRIPT_DIR}/build/tennis" ]; then
    echo "missing binary: ${SCRIPT_DIR}/build/tennis" >&2
    exit 1
fi
if [ ! -f "$MODEL_PATH" ]; then
    echo "missing model: $MODEL_PATH" >&2
    exit 1
fi

export RKNN_CORE_MASK=${RKNN_CORE_MASK:-0}
export AKA_STATE_LOG_INTERVAL_MS=${AKA_STATE_LOG_INTERVAL_MS:-3000}
export ROBOT_CI_MIN_FPS="$MIN_FPS"

exec "${SCRIPT_DIR}/build/tennis" \
    "$MODEL_PATH" "$FEETECH_DEV" "$UVC_INDEX" "$FEETECH_DEV" lekiwi \
    --robot-ci-once --robot-ci-windows "$WINDOWS"
