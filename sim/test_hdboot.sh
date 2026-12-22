#!/bin/bash
# Formats a blank 5 MB hard disk with MS-DOS HFORMAT, then boots from it with no floppy, copies a file and
# checks the directory that DOS prints. Needs your own boot ROM and MS-DOS 2.11.02 system disk, which are
# not part of this project. Takes about 8 minutes.
#   make -C sim sim && sim/test_hdboot.sh boot.rom DOS02112.IMD [folder to keep the results in]
set -eu
[ $# -ge 2 ] || { sed -n '2,5s/^# *//p' "$0"; exit 2; }
sim=${SIM:-$(dirname "$0")/build/Vtandy2k_sim}
rom=$1 dos=$2
if [ $# -ge 3 ]; then out=$3; mkdir -p "$out"; else out=$(mktemp -d); trap 'rm -rf "$out"' EXIT; fi

keys() { # frame=text ... , where ~ is Enter
    local list= arg at text c i
    for arg; do
        at=${arg%%=*} text=${arg#*=}
        for ((i = 0; i < ${#text}; i++)); do
            c=${text:i:1}
            case $c in
                ' ') c=space ;; ':') c=colon ;; '~') c=enter ;;
                '>') list+="$at:+shift,$((at + 1)):.,$((at + 3)):-shift,"; at=$((at + 6)); continue ;;
            esac
            list+="$at:$c,"
            at=$((at + 3))
        done
    done
    echo "${list%,}"
}

run() { # log, options ...
    local log=$1; shift
    "$sim" --headless --bios "$rom" --ram 256 --hdd "$out/c.img" "$@" > "$log" 2>&1 || { tail -5 "$log"; exit 1; }
}

echo "Formatting (1 of 2)..."
head -c 5326848 /dev/zero > "$out/c.img"
run "$out/format.log" --fdd0 "$dos" --fdd0-ro --frames 560 \
    --keys "$(keys 60=~ 68=~ '84=hformat c:/s/b/p~' 155=~ 167=2~ 180=306~ 200=~ 213=~)" \
    --screenshot "$out/format.png"
echo "Booting from C: (2 of 2)..."
run "$out/boot.log" --frames 360 \
    --keys "$(keys 170=~ 180=~ '195=copy command.com z.com~' '290=dir >prn~')" \
    --printer "$out/dir.txt" --screenshot "$out/boot.png"

tr -d '\000' < "$out/dir.txt" | tr '\r' '\n' | tee "$out/listing.txt"
size=$(awk '$1 == "COMMAND" && $2 == "COM" { print $3 }' "$out/listing.txt")
copy=$(awk '$1 == "Z" && $2 == "COM" { print $3 }' "$out/listing.txt")
if [ -n "$size" ] && [ "$size" = "$copy" ]; then
    echo "PASS: formatted, booted from C: and copied a file"
else
    echo "FAIL: DOS did not list COMMAND.COM and its copy on C:"
    exit 1
fi
