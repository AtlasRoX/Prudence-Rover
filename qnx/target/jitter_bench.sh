#!/bin/sh
# Control-loop timing under CPU stress, on the QNX target (root).
# Runs rt_probe (100 Hz at the controller's priority 50, precise timer)
# while cpuhog loads both CPUs at different priorities.
# Output: one line per case: case p50 p99 p99.9 max over1ms over5ms periods (us)
# Usage: jitter_bench.sh [seconds per case]
B=${BIN:-/data/home/root/bin}
S=${1:-30}

run() {   # label, cpuhog args (empty: no load)
    if [ -n "$2" ]; then
        $B/cpuhog $2 -d $((S + 2)) >/dev/null &
        sleep 1
    fi
    printf "%-34s " "$1"
    $B/rt_probe -p 50 -H -d "$S" -q | cut -d' ' -f2-
    wait
}

echo "case                               p50 p99 p99.9 max >1ms >5ms periods (us)"
run "idle"                             ""
run "2 hogs prio 10 rr (like the AI)"  "-n 2 -p 10 -s rr"
run "2 hogs prio 30 fifo"              "-n 2 -p 30 -s fifo"
run "2 hogs prio 49 fifo (just below)" "-n 2 -p 49 -s fifo"
run "4 hogs prio 49 fifo"              "-n 4 -p 49 -s fifo"
