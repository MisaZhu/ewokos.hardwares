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
    K3_SD_IMAGE="$sd_image" timeout 150s "$machine_dir/tools/run_qemu.sh" -no-reboot >"$log" 2>&1 || true
else
    K3_SD_IMAGE="$sd_image" "$machine_dir/tools/run_qemu.sh" -no-reboot >"$log" 2>&1 &
    pid=$!
    sleep 150
    kill "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
fi

# Markers follow the current boot flow: aggregated SMP/IPI report, standard
# /sbin/init (not the old /sbin/boot test program), userspace UART RX.
for marker in \
    '[K3] fdt copied' \
    '[K3] mmu on' \
    '[K3] model=Spacemit K3 QEMU' \
    '[K3] AIA ready' \
    '[K3] smp: 7 secondary cores ready, 6 cores got IPI' \
    '[K3] IPI core 0 received' \
    '[K3] SDHC card ready' \
    '[K3] SDHC sector2 ext3 magic ok' \
    '[K3] SDHC write/read test ok' \
    '[K3] rootfs source=sd' \
    'kernel: loading init ... [ok]' \
    'login:'; do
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
