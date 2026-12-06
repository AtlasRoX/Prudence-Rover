#!/bin/sh
# Start PRUDENCE on the QNX target. Run as root.
# The supervisor starts, watches and restarts every other process.
# Logs go to /tmp/<name>.log.
# Usage: prudence_start.sh [stop] [ai_planner args, e.g. --mode=rocks]
BIN=${BIN:-/data/home/root/bin}
# Demo controls (sim keys set the AI attack mode, kill the AI). DEMO= to disable.
DEMO=${DEMO--D}
PROCS="supervisor ai_planner verifier motor_rm perception rover_io echo_server"

# Supervisor first, or it would restart what we stop.
for p in $PROCS; do
    slay -f "$p" >/dev/null 2>&1
done
[ "$1" = "stop" ] && { echo "PRUDENCE stopped"; exit 0; }
sleep 1
rm -f /tmp/ai_mode
for p in $PROCS; do : >"/tmp/$p.log"; done

"$BIN/supervisor" $DEMO -d "$BIN" -- "$@" >/tmp/supervisor.log 2>&1 &
sleep 3
echo "PRUDENCE started:"
pidin -f an | grep -E "supervisor|rover_io|perception|motor_rm|verifier|ai_planner"
