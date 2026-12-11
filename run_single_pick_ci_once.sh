#!/bin/sh
# One bounded robot hardware flow. The fixture must have its chassis raised.
# A tennis ball is optional: when none is detected, the application still
# verifies camera/NPU throughput and exercises controlled wheel/arm motion.
# A failed first process is retried once to tolerate the known first-open
# Feetech CDC timeout.

set -u

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
# Relocated CI deployments must use their own bundled RKNN runtime.
LD_LIBRARY_PATH="${SCRIPT_DIR}/lib:${LD_LIBRARY_PATH:-}"
export LD_LIBRARY_PATH
pick_park=0
pick_park_flag=
case "${1:-}" in
    --pick-park|--pick-par)
        pick_park=1
        pick_park_flag=--pick-park
        shift
        ;;
esac
MIN_FPS="${1:-12.5}"
demo=0
if [ "$pick_park" -eq 0 ] && [ "$#" -eq 1 ] && [ "$1" = "--demo" ]; then
    demo=1
    # The application still requires two populated inference windows.
    MIN_FPS=0
fi
MODEL_PATH="${MODEL_PATH:-${SCRIPT_DIR}/models/tennis.rknn}"
PICK_CONFIG_PATH="${SCRIPT_DIR}/config/lekiwi_pick_ci_config.txt"
if [ "$pick_park" -eq 1 ]; then
    PICK_CONFIG_PATH="${SCRIPT_DIR}/config/lekiwi_pick_park_config.txt"
    if [ -f "${SCRIPT_DIR}/../config/lekiwi_pick_park_config.txt" ]; then
        PICK_CONFIG_PATH="${SCRIPT_DIR}/../config/lekiwi_pick_park_config.txt"
    fi
fi
FEETECH_DEV="${FEETECH_DEV:-auto}"
UVC_INDEX="${UVC_INDEX:-0}"
if [ "$demo" -eq 0 ] && { [ "$#" -gt 1 ] || ! awk -v value="${MIN_FPS}" 'BEGIN {
    exit !(value ~ /^[0-9]+([.][0-9][0-9]?)?$/ && value + 0 > 0 && value + 0 <= 1000)
}'; }; then
    echo "[ROBOT_CI] RESULT=FAIL reason=invalid_min_fps"
    exit 2
fi

if [ ! -x "${SCRIPT_DIR}/bin/tennis" ]; then
    echo "[ROBOT_CI] RESULT=FAIL reason=missing_binary path=${SCRIPT_DIR}/bin/tennis"
    exit 1
fi
if [ ! -f "${MODEL_PATH}" ]; then
    echo "[ROBOT_CI] RESULT=FAIL reason=missing_model path=${MODEL_PATH}"
    exit 1
fi
if [ "$demo" -eq 0 ] && [ ! -f "${PICK_CONFIG_PATH}" ]; then
    echo "[ROBOT_CI] RESULT=FAIL reason=missing_pick_config path=${PICK_CONFIG_PATH}"
    exit 1
fi
if [ ! -f "${SCRIPT_DIR}/config/lekiwi_pick_config.txt" ]; then
    echo "[ROBOT_CI] RESULT=FAIL reason=missing_board_pick_config path=${SCRIPT_DIR}/config/lekiwi_pick_config.txt"
    exit 1
fi

RKNN_CORE_MASK="${RKNN_CORE_MASK:-0}"
AKA_STATE_LOG_INTERVAL_MS="${AKA_STATE_LOG_INTERVAL_MS:-3000}"
ROBOT_CI_MIN_FPS="${MIN_FPS}"
export RKNN_CORE_MASK AKA_STATE_LOG_INTERVAL_MS
export ROBOT_CI_MIN_FPS

wait_for_usb() {
    timeout="${LEKIWI_USB_ENUM_TIMEOUT:-20}"
    elapsed=0
    checked_ids=0
    camera_ready=0
    feetech_ready=0
    while [ "${elapsed}" -lt "${timeout}" ]; do
        if command -v lsusb >/dev/null 2>&1; then
            checked_ids=1
            camera_ready=0
            feetech_ready=0
            lsusb -d 0ac8:0346 2>/dev/null | grep -q . && camera_ready=1
            lsusb -d 1a86:55d3 2>/dev/null | grep -q . && feetech_ready=1
            if [ "${camera_ready}" -eq 1 ] && [ "${feetech_ready}" -eq 1 ]; then
                echo "[ROBOT_CI] USB_READY camera=0ac8:0346 feetech=1a86:55d3 elapsed_s=${elapsed}"
                return 0
            fi
            sleep 1
            elapsed=$((elapsed + 1))
            continue
        fi

        set -- /dev/bus/usb/*/*
        # Starry images without lsusb fall back to node-count readiness. The
        # application still verifies the exact camera and Feetech devices.
        if [ "$#" -ge 4 ] && [ -e "$4" ]; then
            echo "[ROBOT_CI] USB_READY devices=$# check=node-count elapsed_s=${elapsed}"
            return 0
        fi
        sleep 1
        elapsed=$((elapsed + 1))
    done
    if [ "${checked_ids}" -eq 1 ]; then
        echo "[ROBOT_CI] RESULT=FAIL reason=usb_device_missing camera=${camera_ready} feetech=${feetech_ready} elapsed_s=${elapsed}"
        return 1
    fi
    echo "[ROBOT_CI] RESULT=FAIL reason=usb_enumeration_timeout elapsed_s=${elapsed}"
    return 1
}

run_attempt() {
    attempt="$1"
    echo "[ROBOT_CI] ATTEMPT_BEGIN index=${attempt}/2"
    cd "${SCRIPT_DIR}" || return 1

    case "$(awk -W version 2>&1)" in
        mawk\ *) set -- -W interactive ;;
        *) set -- ;;
    esac

    app_status=0
    {
        if [ "$demo" -eq 1 ]; then
            "${SCRIPT_DIR}/bin/tennis" "${MODEL_PATH}" "${FEETECH_DEV}" "${UVC_INDEX}" \
                "${FEETECH_DEV}" lekiwi --robot-ci-once
        else
            "${SCRIPT_DIR}/bin/tennis" "${MODEL_PATH}" "${FEETECH_DEV}" "${UVC_INDEX}" \
                "${FEETECH_DEV}" lekiwi --robot-ci-once --pick-config "${PICK_CONFIG_PATH}" ${pick_park_flag:+"$pick_park_flag"}
        fi
        printf '\nROBOT_PROCESS_EXIT status=%d\n' "$?"
    } 2>&1 | awk "$@" -v minimum="${MIN_FPS}" -v demo="$demo" -v pick_park="$pick_park" '
function field(key, i, pair) {
    for (i = 2; i <= NF; i++) {
        split($i, pair, "=")
        if (pair[1] == key) return pair[2]
    }
    return ""
}
function numeric(value) { return value ~ /^[0-9]+([.][0-9][0-9]?)?$/ }
{ sub(/\r$/, ""); print; fflush() }
# Intermediate diagnostics do not establish success. Only the application can
# certify that inference, performance, actuators and cleanup all completed.
/^\[ROBOT_CI\] SAFE_POSE=PASS / {
    if (pick_park && field("source") == "pick-park") {
        if (parked++ || completed || exited || field("pose") != "ci-park") invalid = 1
    }
}
/^\[ROBOT_CI\] CI_PARK_BEGIN / {
    if (park_started++ || completed || exited) invalid = 1
}
/^\[ROBOT_CI\] CI_PARK_PASS / {
    if (park_arrived++ || park_started != 1 || completed || exited ||
        field("samples") != "3") invalid = 1
}
/^\[ROBOT_CI\] APPLICATION_PASS / {
    fps = field("effective_fps")
    elapsed = field("elapsed_s")
    processed = field("processed")
    threshold = field("min_fps")
    if (completed++ || exited || field("flow") != "1" ||
        field("perf_windows") != "2" || field("safe_stop") != "1" ||
        field("wheels") != "3" || field("directions") != "2" ||
        field("ball_drive") != "1" ||
        field("bucket_drive") != (pick_park ? "0" : "1") ||
        field("mode") != (pick_park ? "pick-park" : "") ||
        (pick_park && (parked != 1 || park_arrived != 1)) ||
        !numeric(threshold) || threshold + 0 != minimum + 0 ||
        !numeric(fps) || fps + 0 < minimum + 0 ||
        !numeric(elapsed) || elapsed + 0 < 20 ||
        processed !~ /^[0-9]+$/ || processed + 0 <= 0) invalid = 1
    ball_seen = field("ball_seen")
}
/^ROBOT_PROCESS_EXIT / {
    if (exited++) invalid = 1
    status = field("status")
}
END {
    if (!exited || !numeric(status) || status + 0 != 0 || invalid ||
        completed != 1) {
        print "[ROBOT_CI] ATTEMPT_FAIL reason=incomplete_or_failed_process"
        if (pick_park && (park_started || status == "2")) exit 4
        exit 1
    }
    if (demo && ball_seen != "1") exit 3
}' || app_status=$?

    # A successful application reports its verdict after CARRY, verified wheel
    # stop and cleanup. On an early failure, reopen the released bus and recover to
    # that compact pose before retrying or allowing the CI service to finish.
    if [ "${app_status}" -eq 0 ]; then
        return 0
    fi
    if [ "${app_status}" -eq 4 ]; then
        echo "[ROBOT_CI] RESULT=FAIL reason=park_sequence_failed"
        return 3
    fi
    if [ "$demo" -eq 1 ] && [ "$app_status" -eq 3 ]; then
        # The application already completed the flow and verified safe stop.
        echo "[ROBOT_DEMO] RESULT=FAIL reason=ball_not_seen"
        return 3
    fi

    sleep 1
    safe_status=1
    safe_try=1
    while [ "${safe_try}" -le 2 ]; do
        echo "[ROBOT_CI] SAFE_POSE_BEGIN pose=carry try=${safe_try}/2"
        if "${SCRIPT_DIR}/bin/tennis" test-new-arm "${FEETECH_DEV}" task carry; then
            safe_status=0
            echo "[ROBOT_CI] SAFE_POSE=PASS pose=carry try=${safe_try}"
            break
        fi
        echo "[ROBOT_CI] SAFE_POSE_RETRY pose=carry try=${safe_try}"
        safe_try=$((safe_try + 1))
        [ "${safe_try}" -le 2 ] && sleep 1
    done

    if [ "${safe_status}" -ne 0 ]; then
        echo "[ROBOT_CI] SAFE_POSE=FAIL pose=carry attempts=2"
        if [ "$demo" -eq 1 ]; then
            echo "[ROBOT_DEMO] RESULT=FAIL reason=safe_pose_recovery_failed"
            return 3
        fi
        return 1
    fi
    return "${app_status}"
}

wait_for_usb || exit 1

result_label=ROBOT_CI
if [ "$demo" -eq 1 ]; then result_label=ROBOT_DEMO; fi
for attempt_index in 1 2; do
    if run_attempt "$attempt_index"; then
        echo "[$result_label] RESULT=PASS attempts=$attempt_index"
        exit 0
    elif [ "$?" -eq 3 ]; then
        exit 1
    fi
    if [ "$attempt_index" -eq 1 ]; then
        echo "[$result_label] RETRY reason=first_attempt_failed delay_s=1"
        sleep 1
    fi
done

echo "[$result_label] RESULT=FAIL attempts=2"
exit 1
