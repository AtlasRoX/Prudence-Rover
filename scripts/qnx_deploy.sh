#!/usr/bin/env bash
# Build the QNX processes, put them on the VM and (re)start them.
#
# Hardened image (built with --prudence-bin, --pathtrust, --qtd and the
# security policy): PRUDENCE runs only from the signed, read-only system
# partition, so new binaries mean a new image. This rebuilds it (same options,
# scripts/vm_build.sh), reboots the VM and starts PRUDENCE from
# /system/prudence/bin. The data partition is rebuilt too: black boxes on it
# are lost (copy them off first with scp if you need them).
#
# Development image (no /system/prudence): copies the binaries to
# /data/home/root/bin and starts them from there.
#
# Both: signed AI models go to /data/prudence/models, and the binaries to
# /data/home/root/bin (tools for the root shell, prudence_start.sh for the
# test scripts).
# Usage: scripts/qnx_deploy.sh [--no-start]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
set +u; source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null; set -u

make -C "$ROOT/qnx" all
SSH=(ssh -p "${PRUDENCE_SSH_PORT:-2222}" -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR root@localhost)

if "${SSH[@]}" "test -x /system/prudence/bin/supervisor" 2>/dev/null; then
    echo "hardened image: rebuilding it with the new binaries"
    "$ROOT/scripts/vm_stop.sh"
    "$ROOT/scripts/vm_build.sh" >/dev/null
    "$ROOT/scripts/vm_run.sh"
    BIN=/system/prudence/bin
else
    BIN=/data/home/root/bin
fi

# Running binaries cannot be overwritten: stop them first.
"${SSH[@]}" "for p in supervisor ai_planner verifier motor_rm perception rover_io echo_server roverwatch; do slay -f \$p >/dev/null 2>&1; done; sleep 1" || true
"$ROOT/scripts/vm_deploy.sh" "$ROOT"/qnx/out/x86_64/* "$ROOT/qnx/target/prudence_start.sh"
# Signed AI models for the hot-swap demo (make -C qnx models), if built.
if ls "$ROOT"/qnx/out/models/*.pmdl >/dev/null 2>&1; then
    PRUDENCE_DEPLOY_DIR=/data/prudence/models "$ROOT/scripts/vm_deploy.sh" "$ROOT"/qnx/out/models/*
fi

if [ "${1:-}" != "--no-start" ]; then
    "${SSH[@]}" "BIN=$BIN sh $BIN/prudence_start.sh"
fi
