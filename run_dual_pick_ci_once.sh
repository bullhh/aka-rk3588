#!/bin/sh

set -eu

demo=0
pick_park=0
if [ "${1:-}" = "--pick-park" ]; then
    pick_park=1
    shift
fi
if [ "$#" -eq 1 ] && [ "$1" = "--demo" ]; then
    [ "$pick_park" -eq 0 ] || exit 2
    demo=1
    minimum=0
elif [ "$#" -eq 2 ] && [ "$1" = "--min-fps" ]; then
    minimum=$2
else
    echo "Usage: run_dual_pick_ci_once.sh [--pick-park] --min-fps <positive FPS>" >&2
    exit 2
fi

if [ "$demo" -eq 0 ] && ! awk -v value="$minimum" 'BEGIN {
    exit !(value ~ /^[0-9]+([.][0-9][0-9]?)?$/ && value + 0 > 0 && value + 0 <= 1000)
}'; then
    echo "ERROR: --min-fps must be in (0, 1000] with at most two decimal places" >&2
    exit 2
fi

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" >/dev/null 2>&1 && pwd -P)
_AKA_DUAL_PICK_CI_ONCE=$((1 - demo))
_AKA_DUAL_PICK_CI_MIN_FPS=$minimum
_AKA_DUAL_PICK_DEMO_ONCE=$demo
_AKA_DUAL_PICK_CI_PICK_PARK=$pick_park
export _AKA_DUAL_PICK_CI_ONCE _AKA_DUAL_PICK_CI_MIN_FPS _AKA_DUAL_PICK_DEMO_ONCE
export _AKA_DUAL_PICK_CI_PICK_PARK
# mawk buffers pipe input even when each printed record calls fflush().
# Enable line-by-line input for mawk; retain portable options for other awks.
case "$(awk -W version 2>&1)" in
    mawk\ *) set -- -W interactive ;;
    *) set -- ;;
esac
# Preserve the application's status across the POSIX pipeline without pipefail
# or temporary files. Only publisher stdout/stderr enters this checker; guest
# Zephyr UART output is deliberately not part of the acceptance contract.
set +e
{
    "${SCRIPT_DIR}/run_dual_pick.sh"
    printf '\nDUAL_PICK_PROCESS_EXIT status=%d\n' "$?"
} 2>&1 | awk "$@" -v minimum="$minimum" -v demo="$demo" -v pick_park="$pick_park" '
BEGIN {
    expected_checks = pick_park ? "126" : "31"
    minimum_duration = pick_park ? 25000 : 62000
}
function field(key, i, pair) {
    for (i = 2; i <= NF; i++) {
        split($i, pair, "=")
        if (pair[1] == key) return pair[2]
    }
    return ""
}
function numeric(value) { return value ~ /^[0-9]+([.][0-9]+)?$/ }
{ sub(/\r$/, ""); print; fflush() }
/^STARRY_ROBOT_BALL_SEEN ball_seen=1 seq=[0-9]+$/ { ball_seen = 1 }
/^ROBOT_CONFIG_APPLIED / {
    session = field("session")
    if (!numeric(session) || session + 0 == 0 || configured) invalid = 1
    configured = 1
}
/^ROBOT_CONTROL_DONE / {
    cycles = field("cycles")
    if (!configured || control || done || field("session") != session ||
        field("status") != "ok" || !numeric(cycles) ||
        (pick_park ? cycles != "0" : cycles + 0 < 1) ||
        field("checks") != expected_checks) invalid = 1
    control = 1
}
/^STARRY_ROBOT_CI_PERF_WINDOW / {
    fps = field("effective_fps")
    threshold = field("threshold")
    elapsed = field("elapsed_ms")
    if (done || windows >= 2 || field("index") != ((windows + 1) "/2") ||
        !numeric(fps) || fps + 0 < minimum + 0 ||
        !numeric(threshold) || threshold + 0 != minimum + 0 ||
        !numeric(elapsed) || elapsed + 0 < 10000) invalid = 1
    windows++
}
/^STARRY_ROBOT_CI_DONE / {
    duration = field("duration_ms")
    if (done || !control || windows != 2 || field("perf") != "pass" ||
        !numeric(duration) || duration + 0 < minimum_duration) invalid = 1
    done = 1
}
/^DUAL_PICK_APPLICATION_PASS / {
    if (application++ || !done || exited || field("session") != session ||
        field("checks") != expected_checks || field("perf_windows") != "2" ||
        field("cleanup") != "1" || field("ivc_dropped") != "0" ||
        !numeric(field("min_fps")) || field("min_fps") + 0 != minimum + 0 ||
        !numeric(field("duration_ms")) || field("duration_ms") + 0 < minimum_duration) invalid = 1
}
/^DUAL_PICK_APPLICATION_FAIL / { invalid = 1 }
/^DUAL_PICK_PROCESS_EXIT status=/ {
    if (exited) invalid = 1
    status = field("status")
    exited = numeric(status)
}
END {
    if (!exited) exit 1
    if (status + 0 != 0) exit status + 0
    if (invalid || application != 1 || windows != 2 || !done || !configured || !control) {
        print "DUAL_PICK_CI_CHECK_FAILED reason=publisher-result-incomplete-or-invalid"
        exit 1
    }
    if (demo) {
        if (!ball_seen) {
            print "DUAL_PICK_DEMO_FAIL reason=ball-not-seen"
            exit 1
        }
        print "DUAL_PICK_DEMO_PASS ball_seen=1"
    } else {
        print "DUAL_PICK_CI_CHECK_PASS min_fps=" minimum
    }
}'
