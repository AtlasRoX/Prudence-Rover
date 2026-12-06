#!/bin/sh
# Start the PRUDENCE processes on the QNX target. Run as root.
# Logs go to /tmp/<name>.log. Usage: prudence_start.sh [stop]
BIN=${BIN:-/data/home/root/bin}
PROCS="verifier motor_rm perception rover_io echo_server"

for p in $PROCS; do
    slay -f "$p" >/dev/null 2>&1
done
[ "$1" = "stop" ] && { echo "PRUDENCE stopped"; exit 0; }
sleep 1

# rover_io first: it creates /prudence_sensors and owns the sim link.
"$BIN/rover_io" >/tmp/rover_io.log 2>&1 &
sleep 1
"$BIN/perception" >/tmp/perception.log 2>&1 &
"$BIN/motor_rm" >/tmp/motor_rm.log 2>&1 &
sleep 1
"$BIN/verifier" >/tmp/verifier.log 2>&1 &
sleep 1
echo "PRUDENCE started:"
pidin -f an | grep -E "rover_io|perception|motor_rm|verifier"
