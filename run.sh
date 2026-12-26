#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
mode=${1:-debug}
case "$mode" in
    release|debug) ;;
    *) echo 'Usage: ./run.sh [release|debug]' >&2; exit 2 ;;
esac
if [[ -n ${SSH_TTY:-} && -t 0 && -z ${STY:-} && ${0##*/} == run.sh ]]; then
    command -v screen >/dev/null || { echo 'Install GNU Screen first' >&2; exit 1; }
    session=gkd-infantry-tunnel
    if screen -S "$session" -Q windows >/dev/null 2>&1; then
        exec screen -d -r "$session"
    fi
    exec screen -S "$session" ./run.sh "$mode"
fi
binary="./build/linux/$(uname -m)/$mode/infantry_tunnel"
if [[ ${0##*/} == gkd-infantry_tunnel-run ]]; then
    binary=./infantry_tunnel
fi
[[ -x $binary ]] || { echo "Missing executable: $binary" >&2; exit 1; }
command -v cansend >/dev/null || { echo 'Install can-utils first' >&2; exit 1; }
umask 077
exec 9>>/tmp/bubin_robot.lock
flock -n 9 || { echo 'Controller already running' >&2; exit 2; }

cleanup() {
    local result=$? failed=0
    trap - EXIT
    trap '' INT TERM HUP
    for attempt in {1..5}; do
        cansend CAN_CHASSIS 200#0000000000000000 || failed=1
        cansend CAN_GIMBAL 200#0000000000000000 || failed=1
        cansend CAN_CHASSIS 007#FFFFFFFFFFFFFFFD || failed=1
        for motor in 002 005 206; do
            cansend CAN_GIMBAL "${motor}#FFFFFFFFFFFFFFFD" || failed=1
        done
        sleep 0.02
    done
    if (( failed )); then
        echo 'CAN shutdown incomplete; check motor power' >&2
        if (( result == 0 )); then result=1; fi
    fi
    exit "$result"
}

trap cleanup EXIT
request_stop() {
    trap '' INT TERM HUP
    if [[ -n ${child:-} ]]; then
        kill -TERM "$child" 2>/dev/null || true
        wait "$child" || true
        unset child
    fi
    exit "$1"
}
trap 'request_stop 130' INT
trap 'request_stop 143' TERM
trap 'request_stop 129' HUP
env --default-signal=INT "$binary" &
child=$!
result=0
wait "$child" || result=$?
unset child
exit "$result"
