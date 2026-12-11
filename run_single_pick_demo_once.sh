#!/bin/sh
set -eu

if [ "$#" -ne 0 ]; then
    echo "Usage: run_single_pick_demo_once.sh" >&2
    exit 2
fi

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
exec "$script_dir/run_single_pick_ci_once.sh" --demo
