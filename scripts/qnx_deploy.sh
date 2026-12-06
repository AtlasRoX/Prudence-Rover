#!/usr/bin/env bash
# Build the QNX processes, copy them to the running VM and (re)start them.
# Usage: scripts/qnx_deploy.sh [--no-start]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
set +u; source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null; set -u

make -C "$ROOT/qnx" all
SSH=(ssh -p "${PRUDENCE_SSH_PORT:-2222}" -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR root@localhost)
# Running binaries cannot be overwritten: stop them first.
"${SSH[@]}" "for p in supervisor ai_planner verifier motor_rm perception rover_io echo_server; do slay -f \$p >/dev/null 2>&1; done; sleep 1" || true
"$ROOT/scripts/vm_deploy.sh" "$ROOT"/qnx/out/x86_64/* "$ROOT/qnx/target/prudence_start.sh"

if [ "${1:-}" != "--no-start" ]; then
    ssh -p "${PRUDENCE_SSH_PORT:-2222}" -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
        -o LogLevel=ERROR root@localhost "sh /data/home/root/bin/prudence_start.sh"
fi
