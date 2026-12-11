#!/bin/sh
# Pack the NVMe data disk image: ext3 with the llm model, written raw to
# LBA 0 of the SSD (sdfsd -n finds it via the bare-disk ext3 fallback).
# Payload dir: system/build_riscv/k3/nvme (models/llama.gguf lives there,
# NOT in the 64M rootfs image).
set -eu

machine_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
payload="$machine_dir/../../system/build_riscv/k3/nvme"
image="$machine_dir/../../system/build_riscv/k3/nvme.ext3"
mke2fs=${MKE2FS:-/opt/homebrew/opt/e2fsprogs/sbin/mke2fs}
e2fsck=${E2FSCK:-/opt/homebrew/opt/e2fsprogs/sbin/e2fsck}
size=${NVME_SIZE:-1024M}

[ -f "$payload/models/llama.gguf" ] || {
    echo "missing $payload/models/llama.gguf" >&2
    exit 1
}
truncate -s "$size" "$image"
"$mke2fs" -q -t ext3 -b 4096 -I 128 -F -d "$payload" "$image"
"$e2fsck" -fn "$image"
shasum -a 256 "$image"