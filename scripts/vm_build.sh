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

mkdir -p "$VM_DIR"
cd "$VM_DIR"
# --force: allow rebuilding in an existing (non-empty) VM dir.
# Networking is configured by vm_run.sh (QEMU user-mode net + DHCP), not by mkqnximage.
mkqnximage --noprompt --force --type=qemu --arch=x86_64 --hostname=prudence \
    --ip=dhcp --ssh-ident="$HOME/.ssh/id_ed25519.pub" --build "$@"
echo "Image built in $VM_DIR/output. Boot it with scripts/vm_run.sh"
