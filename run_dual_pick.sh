#!/bin/sh

set -eu

if [ "$#" -ne 0 ]; then
    echo "ERROR: run_dual_pick.sh does not accept arguments" >&2
    exit 2
fi

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" >/dev/null 2>&1 && pwd -P)
PERCEPTION_BIN="${SCRIPT_DIR}/bin/tennis-perception"
MODEL_PATH="${SCRIPT_DIR}/models/tennis.rknn"
CALIBRATION_PATH="${SCRIPT_DIR}/config/lekiwi_calibration.json"
PICK_CONFIG_PATH="${SCRIPT_DIR}/config/lekiwi_pick_config.txt"
CAMERA_INDEX=0

if [ ! -x "${PERCEPTION_BIN}" ]; then
    echo "ERROR: perception program is missing or not executable: ${PERCEPTION_BIN}" >&2
    exit 1
fi
if [ ! -f "${MODEL_PATH}" ]; then
    echo "ERROR: RKNN model is missing: ${MODEL_PATH}" >&2
    exit 1
fi
if [ "${_AKA_DUAL_PICK_DEMO_ONCE:-0}" = "1" ]; then
    set -- --robot-demo-once
elif [ "${_AKA_DUAL_PICK_CI_ONCE:-0}" = "1" ]; then
    # The CI configuration owns the threshold; the CI entry point validates it.
    : "${_AKA_DUAL_PICK_CI_MIN_FPS:?CI requires an explicit --min-fps}"
    echo "DUAL_PICK_CI_GATE min_fps=${_AKA_DUAL_PICK_CI_MIN_FPS}"
    set -- --robot-ci-once --min-fps "${_AKA_DUAL_PICK_CI_MIN_FPS}"
    if [ "${_AKA_DUAL_PICK_CI_PICK_PARK:-0}" = "1" ]; then
        PICK_CONFIG_PATH="${SCRIPT_DIR}/config/lekiwi_pick_park_config.txt"
        if [ -f "${SCRIPT_DIR}/../config/lekiwi_pick_park_config.txt" ]; then
            PICK_CONFIG_PATH="${SCRIPT_DIR}/../config/lekiwi_pick_park_config.txt"
        fi
        set -- "$@" --pick-park
    fi
else
    set --
fi

if [ ! -f "${CALIBRATION_PATH}" ] || [ ! -f "${PICK_CONFIG_PATH}" ]; then
    echo "ERROR: robot calibration or pick configuration is missing" >&2
    echo "  calibration: ${CALIBRATION_PATH}" >&2
    echo "  pick config: ${PICK_CONFIG_PATH}" >&2
    exit 1
fi

exec env LD_LIBRARY_PATH="${SCRIPT_DIR}/lib:${LD_LIBRARY_PATH:-}" \
    RKNN_CORE_MASK=0 \
    "${PERCEPTION_BIN}" "${MODEL_PATH}" "${CAMERA_INDEX}" \
    --transport ivc \
    --calibration "${CALIBRATION_PATH}" \
    --pick-config "${PICK_CONFIG_PATH}" \
    --report-every 1 \
    --status-every 60 \
    --pipeline-heartbeat 0 \
    "$@"
