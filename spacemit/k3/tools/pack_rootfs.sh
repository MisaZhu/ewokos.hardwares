#!/bin/sh
set -eu

machine_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
rootfs="$machine_dir/../../../system/build_riscv/k3/rootfs"
image="$machine_dir/../../../system/build_riscv/k3/rootfs.ext3"
mke2fs=${MKE2FS:-/opt/homebrew/opt/e2fsprogs/sbin/mke2fs}
e2fsck=${E2FSCK:-/opt/homebrew/opt/e2fsprogs/sbin/e2fsck}
size=${ROOTFS_SIZE:-64M}

[ -f "$rootfs/sbin/init" ] || {
    echo "missing $rootfs/sbin/init; run build_system.sh first" >&2
    exit 1
}
truncate -s "$size" "$image"
"$mke2fs" -q -t ext3 -b 4096 -I 128 -F -d "$rootfs" "$image"
"$e2fsck" -fn "$image"
shasum -a 256 "$image"
