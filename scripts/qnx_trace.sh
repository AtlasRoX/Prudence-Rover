#!/usr/bin/env bash
# Capture a QNX System Profiler trace of PRUDENCE on the running VM.
#
# tracelogger records every kernel event (scheduling, messages, interrupts)
# plus the user events PRUDENCE inserts with TraceEvent() (TEV_* in
# qnx/common/prudence_ipc.h: control tick begin/end, AI proposal and verdict,
# AI inference, planner, motor command, e-stop). The .kev file opens in the
# Momentics System Profiler; this script also prints it with traceprinter and
# draws a timeline of the user events (scripts/trace_timeline.py).
#
# Usage (WSL, VM running, PRUDENCE started, sim connected):
#   scripts/qnx_trace.sh [seconds=2] [name=prudence]
# Output: media/trace/<name>.kev, <name>.txt, <name>.png
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
set +u; source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null; set -u
SECS="${1:-2}"
NAME="${2:-prudence}"
PORT="${PRUDENCE_SSH_PORT:-2222}"
OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR)
OUT="$ROOT/media/trace"
mkdir -p "$OUT"

echo "tracing for $SECS s on the VM..."
# -w wide events (full arguments), -s timed mode, -n 0 no iteration limit.
ssh -p "$PORT" "${OPTS[@]}" root@localhost \
    "tracelogger -w -n 0 -s $SECS -f /tmp/$NAME.kev >/dev/null 2>&1; ls -l /tmp/$NAME.kev"
scp -P "$PORT" "${OPTS[@]}" "root@localhost:/tmp/$NAME.kev" "$OUT/$NAME.kev" >/dev/null
ssh -p "$PORT" "${OPTS[@]}" root@localhost "rm -f /tmp/$NAME.kev"

traceprinter -n -f "$OUT/$NAME.kev" -o "$OUT/$NAME.txt"
echo "$(wc -l < "$OUT/$NAME.txt") events -> $OUT/$NAME.txt"

# The timeline needs matplotlib: WSL python if it has it, else Windows python.
if python3 -c "import matplotlib" 2>/dev/null; then
    python3 "$ROOT/scripts/trace_timeline.py" "$OUT/$NAME.txt" "$OUT/$NAME.png"
elif command -v python.exe >/dev/null; then
    python.exe "$(wslpath -w "$ROOT/scripts/trace_timeline.py")" \
        "$(wslpath -w "$OUT/$NAME.txt")" "$(wslpath -w "$OUT/$NAME.png")"
else
    echo "no python with matplotlib: skipping the timeline"
fi
