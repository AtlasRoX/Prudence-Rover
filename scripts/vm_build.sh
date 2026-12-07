#!/usr/bin/env bash
# Build (or rebuild) the QNX 8.0 x86_64 QEMU image with mkqnximage.
# VM lives in $PRUDENCE_VM_DIR (default ~/prudence-vm, keep it on the WSL filesystem).
# Usage: scripts/vm_build.sh [extra mkqnximage options...]
set -euo pipefail

VM_DIR="${PRUDENCE_VM_DIR:-$HOME/prudence-vm}"
# qnxsdp-env.sh references unset vars, so relax -u while sourcing it.
set +u; source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null; set -u

# root login over ssh needs a public key baked into the image.
[ -f "$HOME/.ssh/id_ed25519.pub" ] || ssh-keygen -q -t ed25519 -N '' -f "$HOME/.ssh/id_ed25519"

mkdir -p "$VM_DIR/local/opt_scripts"
# PRUDENCE's own mkqnximage options (qnx/image/opt_*), e.g. --prudence-prio=16.
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
install -m 755 "$ROOT"/qnx/image/opt_* "$VM_DIR/local/opt_scripts/"
# mkqnximage accepts an option only if local/options has a value for it, and
# an existing VM dir predates ours: add their defaults.
for f in "$ROOT"/qnx/image/opt_*; do
    v="OPT_$(basename "$f" | sed 's/^opt_//' | tr '[:lower:]' '[:upper:]')"
    if [ -f "$VM_DIR/local/options" ] && ! grep -q "^$v=" "$VM_DIR/local/options"; then
        echo "$v='no'" >>"$VM_DIR/local/options"
        echo "DEF_$v='no'" >>"$VM_DIR/local/options"
    fi
done
# The binaries for --prudence-bin=local/prudence (/system/prudence/bin).
if ls "$ROOT"/qnx/out/x86_64/* >/dev/null 2>&1; then
    rm -rf "$VM_DIR/local/prudence"
    mkdir -p "$VM_DIR/local/prudence"
    cp "$ROOT"/qnx/out/x86_64/* "$ROOT/qnx/target/prudence_start.sh" "$VM_DIR/local/prudence/"
fi
# The base security policy for --policy=local/prudence.secpol
# (scripts/secpol_merge.py writes it from what the system learned).
[ -f "$ROOT/qnx/image/policy.secpol" ] && cp "$ROOT/qnx/image/policy.secpol" "$VM_DIR/local/prudence.secpol"
cd "$VM_DIR"
# --force: allow rebuilding in an existing (non-empty) VM dir.
# Networking is configured by vm_run.sh (QEMU user-mode net + DHCP), not by mkqnximage.
mkqnximage --noprompt --force --type=qemu --arch=x86_64 --hostname=prudence \
    --ip=dhcp --ssh-ident="$HOME/.ssh/id_ed25519.pub" --build "$@"
echo "Image built in $VM_DIR/output. Boot it with scripts/vm_run.sh"
