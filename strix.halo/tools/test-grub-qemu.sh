#!/bin/bash
# test-grub-qemu.sh — 造一个 UEFI GRUB(multiboot2) 测试盘并在 QEMU+OVMF 里启动
# EwokOS，用于上真机前验证 multiboot2 交接 / MADT / ramdisk / login。需 sudo。
# 用法: sudo ./test-grub-qemu.sh
set -euo pipefail
SRC=${SRC:-$(cd "$(dirname "$0")/.." && pwd)}
IMG=${IMG:-/tmp/grubtest.img}
MNT=/mnt/grubtest
SER=/tmp/grubtest-serial.log
OVMF=${OVMF:-/usr/share/OVMF/OVMF_CODE_4M.fd}

[ "$(id -u)" = 0 ] || { echo "must run as root (sudo)"; exit 1; }

echo "== build UEFI grub test disk =="
rm -f "$IMG"
truncate -s 256M "$IMG"
parted -s "$IMG" mklabel gpt mkpart primary fat32 1MiB 100% set 1 esp on
LOOP=$(losetup -f --show -P "$IMG")
trap 'umount "$MNT" 2>/dev/null || true; losetup -d "$LOOP" 2>/dev/null || true' EXIT
mkfs.vfat -F 32 "${LOOP}p1"
mkdir -p "$MNT"
mount "${LOOP}p1" "$MNT"
grub-install --target=x86_64-efi --efi-directory="$MNT" \
    --boot-directory="$MNT/boot" --removable --no-nvram "$LOOP"
mkdir -p "$MNT/boot/ewokos"
cp "$SRC/kernel/kernel32.elf" "$MNT/boot/ewokos/kernel32.elf"
cp "$SRC/system/root_x86.img" "$MNT/boot/ewokos/initrd.img"
cat > "$MNT/boot/grub/grub.cfg" <<'EOF'
set timeout=3
set default=0
menuentry 'EwokOS mb2' {
    insmod part_gpt
    insmod fat
    set root=(hd0,gpt1)
    multiboot2 /boot/ewokos/kernel32.elf
    module2 /boot/ewokos/initrd.img
}
EOF
sync
umount "$MNT"
losetup -d "$LOOP"
trap - EXIT

echo "== boot QEMU+OVMF from grub disk =="
ps -eo pid,comm | awk '$2 ~ /qemu-system/ {print $1}' | xargs -r kill 2>/dev/null || true
sleep 1
rm -f "$SER"
cp -f "$OVMF" /tmp/grubtest-OVMF.fd
setsid nohup qemu-system-x86_64 -accel kvm -cpu host -M q35 -m 2048 -smp 8 \
    -drive if=pflash,format=raw,file=/tmp/grubtest-OVMF.fd,readonly=on \
    -display none -vga std -serial file:"$SER" -no-reboot -no-shutdown \
    -drive file="$IMG",format=raw,if=ide,index=0,media=disk \
    > /tmp/grubtest-qemu.out 2>&1 < /dev/null &
sleep 55
echo "=== serial markers ==="
grep -E "mb2 handover|madt|ramdisk|login:|unsupported|panic" "$SER" | head -8
echo "=== tail ==="
tail -3 "$SER"
echo "serial: $SER"