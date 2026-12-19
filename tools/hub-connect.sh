#!/bin/sh
# Makes sure adb can reach a Control Hub: USB first, then the hub's Wi-Fi
# address. If adb is stuck, restarts it once. Keeps trying for WAIT_SECONDS
# so a hub that is still booting gets picked up when it comes online.
#
# Usage: tools/hub-connect.sh [HUB_IP] [HUB_PORT] [WAIT_SECONDS]
set -eu

HUB_IP="${1:-192.168.43.1}"
HUB_PORT="${2:-5555}"
WAIT_SECONDS="${3:-60}"

if ! command -v adb >/dev/null 2>&1; then
    echo "error: adb not on PATH — install Android platform-tools" >&2
    exit 1
fi

# Runs adb with a time limit: a wedged adb server makes every call hang,
# and adb connect can hang for over a minute when the address doesn't answer.
adb_for() {
    secs=$1; shift
    adb "$@" &
    pid=$!
    ( sleep "$secs"; kill "$pid" 2>/dev/null ) >/dev/null 2>&1 &
    watchdog=$!
    wait "$pid" 2>/dev/null
    status=$?
    kill "$watchdog" 2>/dev/null || true
    wait "$watchdog" 2>/dev/null || true
    return $status
}

listing() {
    adb_for 5 devices 2>/dev/null | awk 'NR>1 && NF'
}

reachable() {
    listing | awk '$2=="device" {found=1} END {exit found?0:1}'
}

# Drops Wi-Fi entries that are offline (adb connect won't redo a listed address),
# and every Wi-Fi entry when a hub is on USB, so adb sees one device: with two,
# Gradle's own adb calls fail with "more than one device".
tidy() {
    list=$(listing)
    usb=$(printf '%s\n' "$list" | awk '$2=="device" && $1 !~ /:/ {print $1}')
    stale=$(printf '%s\n' "$list" | awk -v usb="$usb" '$1 ~ /:/ && (usb != "" || $2 != "device") {print $1}')
    [ -n "$stale" ] || return 0
    for serial in $stale; do
        adb_for 3 disconnect "$serial" >/dev/null 2>&1 || true
    done
    # adb can keep listing an offline address after disconnect; only a restart clears it.
    if listing | awk '$1 ~ /:/ && $2 != "device" {found=1} END {exit found?0:1}'; then
        adb_for 5 kill-server >/dev/null 2>&1 || pkill -x adb 2>/dev/null || true
    fi
}

try() {
    tidy
    reachable && return 0
    adb_for 3 connect "$HUB_IP:$HUB_PORT" >/dev/null 2>&1 || true
    reachable
}

try && exit 0
# A wedged server ignores kill-server, so kill it outright.
adb_for 5 kill-server >/dev/null 2>&1 || pkill -x adb 2>/dev/null || true
try && exit 0

echo "waiting for a Control Hub over USB or Wi-Fi (Ctrl-C to stop)..." >&2
deadline=$(($(date +%s) + WAIT_SECONDS))
while [ "$(date +%s)" -lt "$deadline" ]; do
    sleep 2
    if try; then
        echo "connected" >&2
        exit 0
    fi
done

echo "error: no Control Hub after ${WAIT_SECONDS}s — check the cable or join the hub's network" >&2
exit 1
