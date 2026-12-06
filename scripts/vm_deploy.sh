#!/usr/bin/env bash
# Copy files (e.g. cross-compiled binaries) to the running QNX VM over the forwarded ssh port.
# Usage: scripts/vm_deploy.sh <files...>
# Destination: $PRUDENCE_DEPLOY_DIR on QNX (default /data/home/root/bin), created if missing.
set -euo pipefail

[ $# -gt 0 ] || { echo "usage: $0 <files...>" >&2; exit 2; }
SSH_PORT="${PRUDENCE_SSH_PORT:-2222}"
DEST="${PRUDENCE_DEPLOY_DIR:-/data/home/root/bin}"
opts=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR)

ssh -p "$SSH_PORT" "${opts[@]}" root@localhost "mkdir -p $DEST"
# -O: legacy scp protocol (does not depend on sftp-server on the target).
scp -O -P "$SSH_PORT" "${opts[@]}" "$@" "root@localhost:$DEST/"
ssh -p "$SSH_PORT" "${opts[@]}" root@localhost "chmod +x $DEST/* && ls -l $DEST"
