#!/usr/bin/env bash
# Copy what secpolgenerate learned on the VM (image built with --secpol=open)
# to media/secpol/: policy (rules the system needed), errors (requests a
# restricted type was refused), unused (rules of the base policy not needed).
# Usage: scripts/vm_secpol_harvest.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PORT="${PRUDENCE_SSH_PORT:-2222}"
OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR)
OUT="$ROOT/media/secpol"
mkdir -p "$OUT"
for f in policy errors unused; do
    ssh -p "$PORT" "${OPTS[@]}" root@localhost "cat /dev/secpolgenerate/$f" >"$OUT/$f.txt"
    echo "$f: $(grep -vc '^#' "$OUT/$f.txt" || true) lines -> $OUT/$f.txt"
done
