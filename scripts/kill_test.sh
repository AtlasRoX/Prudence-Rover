#!/usr/bin/env bash
# D3 fault test: while the rover drives, kill (or freeze) each QNX process in
# turn. Run it with the sim already driving, e.g. sim started with --log=1.
# Every fault must end in a safe stop, then the supervisor restarts the
# process and the drive continues.
# Usage: scripts/kill_test.sh [gap_seconds]
set -euo pipefail
GAP=${1:-9}
SSH=(ssh -p "${PRUDENCE_SSH_PORT:-2222}" -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR root@localhost)

fault() {
    echo "$(date +%T.%N | cut -c1-12) FAULT: $*"
    "${SSH[@]}" "$1" >/dev/null 2>&1 || true
}

sleep "$GAP"; fault "slay -s KILL verifier"     # control loop gone: motor dead-man
sleep "$GAP"; fault "slay -s KILL perception"   # map goes stale: verifier stops
sleep "$GAP"; fault "slay -s KILL motor_rm"     # no commands: sim motor watchdog
sleep "$GAP"; fault "slay -s KILL rover_io"     # link lost: sim motor watchdog
sleep "$GAP"; fault "slay -s KILL ai_planner"   # untrusted AI gone: A* fallback
sleep "$GAP"; fault "slay -s STOP verifier"     # hang: supervisor kills it
sleep "$GAP"
"${SSH[@]}" "tail -n 40 /tmp/supervisor.log"
