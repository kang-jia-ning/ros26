#!/usr/bin/env bash
# Run several independent acceptance runs back to back. Each run gets its own
# Gazebo session, a fresh random layout and a single category, which is the
# formal task shape: one round handles one category from the pool.
#
# usage: run-batch.sh <prefix> <first-port> <rounds> [layout]
#   Every round runs Food, Daily_Necessities and Electronics, in that order.
#   Run i listens on ROS port <first-port>+i. layout defaults to random and
#   accepts the same values as run-layout.sh.
# Progress is appended to /tmp/<prefix>.batch.log, one line per finished run.
set -u
cd "$(dirname "$0")/../.."
prefix=${1:?prefix required}
port0=${2:?first port required}
rounds=${3:?rounds required}
layout=${4:-random}
root=/home/ucar/gazebo_evidence/parking-resume-20261116
log=/tmp/${prefix}.batch.log
# The test-only fault injection must never leak into a coverage batch.
unset SIM_COLLAB_TEST_DEADLOCK_BOX
note() { printf '%s %s\n' "$(date +%H:%M:%S)" "$*" >>"$log"; }

note "batch start head=$(git rev-parse --short HEAD) port0=$port0 rounds=$rounds layout=$layout"
i=0
for round in $(seq 1 "$rounds"); do
  for cat in Food Daily_Necessities Electronics; do
    i=$((i+1))
    for attempt in "" b; do
      name="${prefix}-${i}-${cat}${attempt}"
      note "start $name"
      CATEGORIES="$cat" bash tools/entrance_acceptance/run-layout.sh "$name" "$((port0+i))" "$layout" >"/tmp/${name}.log" 2>&1
      dir=$(cat "$root/${name}.path" 2>/dev/null || echo "")
      code=$(cat "${dir:-/nonexistent}/run-exit-code.txt" 2>/dev/null || echo none)
      # A run that reached a task result is final, pass or fail. Only a run
      # that died before any result, a start-up flake, is retried once.
      if [ -n "$dir" ] && compgen -G "$dir/*/result.json" >/dev/null; then
        note "end $name exit=$code $(python3 tools/entrance_acceptance/batch-line.py "$dir" "$cat" 2>&1 | tail -n 1) dir=$dir"
        break
      fi
      note "end $name exit=$code NO_RESULT dir=${dir:-none}"
    done
  done
done
note "batch done runs=$i"
