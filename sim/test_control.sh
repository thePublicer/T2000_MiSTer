#!/bin/bash
# Checks live control (--control and simctl.sh). Uses an empty boot ROM, so nothing else is needed.
#   make -C sim sim && sim/test_control.sh
set -u
here=$(cd "$(dirname "$0")" && pwd)
sim=${SIM:-$here/build/Vtandy2k_sim}
out=$(mktemp -d); pid=
trap '[ -z "$pid" ] || kill "$pid" 2>/dev/null; rm -rf "$out"' EXIT
export TIMEOUT=20
passed=0 failed=0
check() { # name, command ...
    local name=$1; shift
    if "$@" > "$out/last" 2>&1; then passed=$((passed + 1)); echo "[PASS] $name"
    else failed=$((failed + 1)); echo "[FAIL] $name"; sed 's/^/       /' "$out/last"; fi
}
no() { ! "$@"; }
main() { "$here/simctl.sh" "$out/a" "$@"; }
copy() { "$here/simctl.sh" "$out/b" "$@"; }
frame() { tail -1 "$out/$1/log" | sed 's/^\[\([0-9]*\)\].*/\1/'; }

mkdir "$out/a" "$out/b"
head -c 8192 /dev/zero > "$out/rom"
head -c 368640 /dev/zero | tr '\0' 1 > "$out/disk 1.img"
head -c 368640 /dev/zero | tr '\0' 2 > "$out/disk2.img"
"$sim" --headless --bios "$out/rom" --fdd0 "$out/disk 1.img" --control "$out/a" > "$out/a/out" 2>&1 &
pid=$!

check "Starts and answers"              main 'wait 2'
before=$(frame a); sleep 0.5; main 'log off' > /dev/null
check "Stands still between commands"   [ "$before" = "$(frame a)" ]
main 'wait 5' > /dev/null
check "Waits the right number of frames" [ "$(frame a)" = $((before + 5)) ]
check "Keys, text and mouse"            main 'keys a +shift -shift enter' 'type dir >prn, b:' 'mouse 5:-5:1 0:0:0'
check "Rejects a wrong key"             no main 'keys nosuchkey'
check "Rejects a wrong command"         no main 'nosuchcommand'
check "Saves a picture"                 main 'shot screen 1'
check "Picture is there"                [ -s "$out/a/screen 1.png" ]
check "Saves a disk"                    main "save a $out/saved.img"
check "Saved disk is the same"          cmp "$out/saved.img" "$out/disk 1.img"
check "Rejects a missing disk"          no main "mount a $out/none.img"
check "Keeps the disk after that"       main "save a $out/saved2.img"
check "Changes a disk"                  main "mount a $out/disk2.img:ro" "save a $out/saved3.img"
check "New disk is in the drive"        cmp "$out/saved3.img" "$out/disk2.img"
if [ "${OS:-}" != Windows_NT ]; then
    check "Makes a copy"                main "fork $out/b"
    check "Copy answers"                copy 'wait 3' 'eject a'
    check "Copy has no disk now"        no copy "save a $out/none.img"
    check "Original still has its disk" main "save a $out/saved4.img"
    check "Copy ends"                   copy 'quit'
    check "Original goes on"            main 'reset' 'wait 1'
fi
check "Ends"                            main 'quit'
check "Ends without an error"           wait "$pid"; pid=
check "Disk images are unchanged"       cmp "$out/saved.img" "$out/disk 1.img"
echo "$passed passed, $failed failed"
[ "$failed" = 0 ]
