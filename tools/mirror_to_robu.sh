#!/bin/bash
# Copies this repo's code from the Mac (the master copy) to ROBU, then checks that the two match.
#   tools/mirror_to_robu.sh             copy what differs, then check
#   tools/mirror_to_robu.sh -n          only show what differs, copy nothing
#   ROBU_HOST=192.168.1.20 tools/mirror_to_robu.sh     ROBU at another address
# Files that ROBU has and the Mac does not are listed, never deleted. ROBU's versions of the files copied are
# overwritten: edit on the Mac, not on ROBU.
set -u
ROBU="root@${ROBU_HOST:-192.168.1.9}"
DEST="${ROBU_DIR:-/root/AutoBot18}/"
cd "$(dirname "$0")/.." || exit 1

only_show=0
case "${1:-}" in
    "") ;;
    -n) only_show=1 ;;
    *)  sed -n '2,7p' "$0"; exit 2 ;;
esac

# Never copied: git, build outputs, and files that belong to one machine. ride_logs and floor_cam.txt stay on the
# Mac; wheel_cal.txt is ROBU's own (straight_cal and RCBot3 write it there)
EXCLUDES=(.git/ .claude/ .DS_Store '*.o' '*.exe' '*.pyc' __pycache__/ server_mac rc_remote object.txt
          CMakeCache.txt cmake_install.cmake CMakeFiles/ '*.bak-*'
          /docs/build/ /build/ /ride_logs/ /floor_cam.txt /wheel_cal.txt)
OPTS=(-rl --checksum -i -e "ssh -o ConnectTimeout=6 -o LogLevel=ERROR")
for e in "${EXCLUDES[@]}"; do OPTS+=("--exclude=$e"); done

fail() { echo "$1" >&2; exit 1; }

if ! diff=$(rsync -n "${OPTS[@]}" ./ "$ROBU:$DEST"); then fail "ROBU does not answer at $ROBU (is it on?): nothing copied"; fi
if [ -z "$diff" ]; then
    echo "ROBU already has the same code"
elif [ $only_show = 1 ]; then
    echo "Differs on ROBU (not copied):"; echo "$diff"
else
    echo "Copying to $ROBU:$DEST"; echo "$diff"
    rsync "${OPTS[@]}" ./ "$ROBU:$DEST" > /dev/null || fail "The copy was cut off: run this again"
    left=$(rsync -n "${OPTS[@]}" ./ "$ROBU:$DEST") || fail "Copied, but the check could not reach ROBU: run this again"
    [ -z "$left" ] || fail "Still different after the copy:
$left"
    echo "Done: ROBU has the same code"
fi

extra=$(rsync -n --delete "${OPTS[@]}" ./ "$ROBU:$DEST" | grep -i 'deleting')
[ -z "$extra" ] || { echo "Only on ROBU (left there):"; echo "$extra" | sed 's/.*deleting */  /'; }
exit 0
