#!/usr/bin/env bash
# Stop the QNX VM started by vm_run.sh.
set -euo pipefail

VM_DIR="${PRUDENCE_VM_DIR:-$HOME/prudence-vm}"
pidfile="$VM_DIR/output/qemu.pid"

if [ -f "$pidfile" ] && kill -0 "$(cat "$pidfile")" 2>/dev/null; then
    kill "$(cat "$pidfile")"
    echo "VM stopped."
else
    echo "VM not running."
fi
rm -f "$pidfile"
