#!/bin/sh
set -eu

machine_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
build_dir="$machine_dir/build"
log="$build_dir/qemu-smoke.log"
mkdir -p "$build_dir"

"$machine_dir/tools/build_kernel.sh" -j8
"$machine_dir/tools/build_system.sh"
make -C "$machine_dir/tools"
"$machine_dir/tools/pack_rootfs.sh"
[ -x "$machine_dir/../../system/build_riscv/k3/rootfs/drivers/k3/net" ] || {
    echo "missing K3 network driver" >&2
    exit 1
}
sd_image="$build_dir/sd-test.img"
cp "$machine_dir/../../system/build_riscv/k3/rootfs.ext3" "$sd_image"

if command -v timeout >/dev/null 2>&1; then
    (sleep 2; printf 'AI') | K3_SD_IMAGE="$sd_image" timeout 8s "$machine_dir/tools/run_qemu.sh" -no-reboot >"$log" 2>&1 || true
else
    (sleep 2; printf 'AI'; sleep 6) | K3_SD_IMAGE="$sd_image" "$machine_dir/tools/run_qemu.sh" -no-reboot >"$log" 2>&1 &
    pid=$!
    sleep 8
    kill "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
fi

for marker in \
    '[K3] fdt copied' \
    '[K3] mmu on' \
    '[K3] model=Spacemit K3 QEMU' \
    '[K3] AIA ready' \
    '[K3] secondary core 1 ready' \
    '[K3] secondary core 2 ready' \
    '[K3] secondary core 3 ready' \
    '[K3] secondary core 4 ready' \
    '[K3] secondary core 5 ready' \
    '[K3] secondary core 6 ready' \
    '[K3] secondary core 7 ready' \
    '[K3] IPI core 0 received' \
    '[K3] IPI core 1 received' \
    '[K3] IPI core 2 received' \
    '[K3] IPI core 3 received' \
    '[K3] IPI core 4 received' \
    '[K3] IPI core 5 received' \
    '[K3] IPI core 6 received' \
    '[K3] SDHC card ready' \
    '[K3] SDHC sector2 ext3 magic ok' \
    '[K3] SDHC write/read test ok' \
    '[K3] rootfs source=sd' \
    '[K3-QEMU] user init online machine=spacemit-k3 cores=8 page=4096' \
    '[K3-QEMU] GMAC metadata' \
    '[K3-QEMU] user heap ok' \
    '[K3-QEMU] SMP worker id=' \
    '[K3-QEMU] SMP thread stress ok threads=4' \
    '[K3-QEMU] SMP TLS ok threads=4' \
    '[K3-QEMU] timer delta=' \
    '[K3] uart rx=0x41' \
    '[K3] uart rx=0x49'; do
    grep -Fq "$marker" "$log" || {
        echo "missing QEMU marker: $marker" >&2
        exit 1
    }
done

for forbidden in \
    'Unhandled exception' \
    'data abort' \
    'nested data abort' \
    'kernel bug' \
    ':FAIL' \
    'SMP thread stress failed' \
    'panic:'; do
    if grep -Fq "$forbidden" "$log"; then
        echo "forbidden QEMU marker: $forbidden" >&2
        exit 1
    fi
done

shasum -a 256 \
    "$machine_dir/kernel/kernel7.qemu.img" \
    "$machine_dir/tools/m-mode-firmware.bin" \
    "$machine_dir/tools/k3-qemu.dtb" \
    "$machine_dir/../../system/build_riscv/k3/rootfs/drivers/k3/net" \
    "$machine_dir/../../system/build_riscv/k3/rootfs.ext3" \
    > "$build_dir/SHA256SUMS"
echo "K3 QEMU smoke test passed: $log"
