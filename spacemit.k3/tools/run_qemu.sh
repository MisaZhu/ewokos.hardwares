#!/bin/sh
set -eu

machine_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
kernel="$machine_dir/kernel/kernel7.qemu.img"
k3_root=${K3_ROOT:-$(CDPATH= cd -- "$machine_dir/../../../k3" && pwd)}
qemu=${QEMU:-$k3_root/qemu-11.1.3/build-k3/qemu-system-riscv64}

make -C "$machine_dir/tools"
[ -f "$kernel" ] || {
    echo "missing $kernel; build the K3 kernel first" >&2
    exit 1
}

if [ -n "${K3_SD_IMAGE:-}" ]; then
    set -- -drive "file=$K3_SD_IMAGE,format=raw,if=sd,index=0" "$@"
fi

exec "$qemu" \
    -M spacemit-k3 -smp 8 -m 2G -nographic -serial mon:stdio \
    -bios "$machine_dir/tools/m-mode-firmware.bin" \
    -device loader,file="$kernel",addr=0x104000000 \
    -device loader,file="$machine_dir/tools/k3-qemu.dtb",addr=0x138000000 \
    -device loader,file="$machine_dir/../../system/build_riscv/k3/rootfs.ext3",addr=0x130000000 \
    "$@"
