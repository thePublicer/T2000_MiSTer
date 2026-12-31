#!/bin/bash
# Sends commands to a simulator started with --headless --control <folder>, and waits until they are done.
# Shows each command with the frame it ran at. Ends with an error if a command failed.
#   sim/simctl.sh folder 'type dir' 'keys enter' 'wait 30' 'shot dir'
# The commands are listed in Readme.md. TIMEOUT is the longest wait in seconds (default 100).
set -eu
[ $# -ge 2 ] || { sed -n '2,6s/^# *//p' "$0"; exit 2; }
dir=$1; shift
mark="# done $$-$RANDOM$RANDOM"
skip=0; [ ! -f "$dir/log" ] || skip=$(wc -l < "$dir/log")
printf '%s\n' "$@" "log-mark $mark" >> "$dir/in"
for ((i = 0; i < ${TIMEOUT:-100} * 10; i++)); do
    new=$(tail -n +$((skip + 1)) "$dir/log" 2>/dev/null || true)
    if grep -qF -- "$mark" <<< "$new" || grep -q '^\[[0-9]*\] quit$' <<< "$new"; then
        new=$(grep -vF 'log-mark ' <<< "$new" || true)
        echo "$new"
        ! grep -q '  ERROR: ' <<< "$new"; exit
    fi
    sleep 0.1
done
echo "Still running after ${TIMEOUT:-100} s" >&2
exit 3
