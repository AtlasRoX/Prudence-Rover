#!/usr/bin/env bash
# Boot the QNX VM headless under QEMU/KVM with user-mode networking (no root needed).
# Host ports (WSL localhost, which WSL2 forwards to Windows localhost):
#   $PRUDENCE_SSH_PORT (default 2222) -> QNX 22 (ssh)
#   each port in $PRUDENCE_FWD_PORTS (default "5555") -> same port on QNX
# Serial console log: $PRUDENCE_VM_DIR/output/qemu.out
set -euo pipefail

VM_DIR="${PRUDENCE_VM_DIR:-$HOME/prudence-vm}"
SSH_PORT="${PRUDENCE_SSH_PORT:-2222}"
FWD_PORTS="${PRUDENCE_FWD_PORTS:-5555}"
cd "$VM_DIR"

if [ -f output/qemu.pid ] && kill -0 "$(cat output/qemu.pid)" 2>/dev/null; then
    echo "VM already running (pid $(cat output/qemu.pid))."; exit 0
fi

# Reuse the RAM/CPU/MAC that mkqnximage chose (output/options holds OPT_* vars).
source output/options

fwd="hostfwd=tcp::${SSH_PORT}-:22"
for p in $FWD_PORTS; do fwd="$fwd,hostfwd=tcp::${p}-:${p}"; done

kvm=(-cpu max)
[ -w /dev/kvm ] && kvm=(-enable-kvm -cpu host)

rm -f output/qemu.out
qemu-system-x86_64 "${kvm[@]}" -smp "$OPT_CPU" -m "$OPT_RAM" \
    -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 \
    -kernel output/ifs.bin \
    -netdev "user,id=net0,$fwd" -device "virtio-net-pci,netdev=net0,mac=$OPT_MACADDR" \
    -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0 \
    -display none -monitor none -serial file:output/qemu.out \
    -pidfile output/qemu.pid -daemonize

# Wait for sshd to answer on the forwarded port (boot takes a few seconds).
echo -n "Booting QNX (pid $(cat output/qemu.pid))"
for _ in $(seq 60); do
    if ssh -p "$SSH_PORT" -o BatchMode=yes -o ConnectTimeout=2 -o StrictHostKeyChecking=no \
        -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR root@localhost true 2>/dev/null; then
        echo " up."
        echo "ssh:  ssh -p $SSH_PORT -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null root@localhost"
        echo "      (or qnxuser/qnxuser with a password). Forwarded ports: $FWD_PORTS"
        exit 0
    fi
    echo -n "."; sleep 2
done
echo; echo "sshd did not answer within 120 s; see $VM_DIR/output/qemu.out" >&2; exit 1
