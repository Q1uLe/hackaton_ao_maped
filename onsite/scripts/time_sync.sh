#!/usr/bin/env bash
# Time synchronisation per the organisers' note (local NTP server, chrony). Go1 clocks drift and jump.
# Do this BEFORE starting ROS 2 nodes and the bag: makestep jumps the clock.
#
#   scripts/time_sync.sh check        offset of this machine to $NTP_SERVER (does not change the clock)
#   scripts/time_sync.sh head         set the head clock once from $NTP_SERVER (needs root: uses a privileged container)
#   scripts/time_sync.sh body         set both body Nanos' clocks from the head clock (via ssh, asks for sudo password)
#   scripts/time_sync.sh all          head, then body
#
# Why a container for the head: the team account on the head has no sudo; a privileged container
# (the same one the solution runs in) may set the clock. If you DO have sudo on the host, the organisers'
# way is better (permanent): apt install chrony; in /etc/chrony/chrony.conf comment out pool/server lines
# and add `server 192.168.88.50 iburst`; systemctl restart chrony; chronyc sources -n -v (want ^*).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

DOCKER="$(docker_cmd)"
chrony_in_container() {  # run chronyd from the head image, bypassing the image entrypoint
    $DOCKER run --rm --privileged --network host --entrypoint chronyd "$HEAD_IMAGE" "$@"
}

do_check() {
    info "NTP server $NTP_SERVER, local time $(date -u '+%F %T') UTC"
    if command -v chronyc >/dev/null 2>&1 && chronyc tracking >/dev/null 2>&1; then
        chronyc tracking | grep -E "Reference|Stratum|System time|Leap"
        chronyc sources -n | grep -E "\^[*+-]" || echo "no selected source (want '^* $NTP_SERVER')"
    else
        info "no chronyd on the host, asking the server once (query only)"
        chrony_in_container -Q "server $NTP_SERVER iburst" 2>&1 | tail -3
    fi
}

do_head() {
    info "setting the head clock once from $NTP_SERVER"
    chrony_in_container -q "server $NTP_SERVER iburst" 2>&1 | tail -5
    info "head clock now: $(date -u '+%F %T') UTC"
}

do_body() {
    local epoch; epoch="$(date -u +%s)"
    for nano in "$GO1_BODY_NANO_1" "$GO1_BODY_NANO_2"; do
        info "body Nano $nano: date -u -s @$epoch (sudo password: see the organisers' note)"
        ssh_body "$nano" -t "sudo date -u -s @$epoch"
    done
}

case "${1:-check}" in
    check) do_check;;
    head)  do_head;;
    body)  do_body;;
    all)   do_head; do_body;;
    *) sed -n '2,16p' "${BASH_SOURCE[0]}"; exit 1;;
esac
