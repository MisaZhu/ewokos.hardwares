#!/bin/bash
# install-grub.sh — 在真机 GRUB 上加 EwokOS 启动条目（默认仍 Linux）。
#
# 单一位置布局（共用同一组文件）：
#   ESP /boot/efi/EFI/ewokos/{BOOTX64.EFI,KERNEL.ELF,ROOTFS.IMG}
#   system(持久 rootfs 分区) -> /dev/nvme0n1p2 (默认 /mnt/ewokos)
#
# ROOTFS.IMG 现在是 bootstrap initramfs (system/initramfs.img, 由
# `make initramfs` 生成)，不是完整 rootfs；启动流程:
#   GRUB/UEFI -> bootstrap initramfs (sdfsd -b /) -> sdfsd -n / (NVMe 首个
#   ext3 分区) -> switchroot -> 持久 rootfs。完整 rootfs (root_x86.img)
#   写入 /dev/nvme0n1p2 作为持久系统，由 --format 更新。
# 两个 GRUB 菜单项都从 ESP 的 \EFI\ewokos 读取同一份 KERNEL.ELF/ROOTFS.IMG：
#   1. multiboot2 KERNEL.ELF + ROOTFS.IMG（GRUB multiboot2 交接）
#   2. chainloader BOOTX64.EFI（UEFI stub，带完整 bootinfo v5 ACPI 表）
# 不再写入 /boot/ewokos（ext4 分区 UEFI SFS 不可读）。
#
# 用法（需 sudo，破坏性步骤由本人执行）：
#   sudo ./install-grub.sh            # 只装 ESP 文件 + GRUB 条目（不动分区）
#   sudo ./install-grub.sh --format   # 额外把 p2 格式化为 ext3 并写入 system
#
# 默认启动项不变（GRUB_DEFAULT=0=Linux）；仅把菜单显示出来以便手工选 EwokOS。
set -euo pipefail

# Derive the tree from the script's own location so it works under sudo
# (where $HOME becomes /root), not from $HOME.
SRC=${SRC:-$(cd "$(dirname "$0")/.." && pwd)}
ESP=${ESP:-/boot/efi}
BOOTDIR="$ESP/EFI/ewokos"
PART=${PART:-/dev/nvme0n1p2}
MNT=${MNT:-/mnt/ewokos}

[ "$(id -u)" = 0 ] || { echo "must run as root (sudo)"; exit 1; }
[ -d "$ESP/EFI" ] || { echo "$ESP/EFI not present"; exit 1; }
[ -f "$SRC/kernel/kernel.elf" ] || { echo "missing $SRC/kernel/kernel.elf"; exit 1; }
[ -f "$SRC/kernel/boot/uefi/BOOTX64.EFI" ] || { echo "missing $SRC/kernel/boot/uefi/BOOTX64.EFI"; exit 1; }
[ -f "$SRC/system/root_x86.img" ] || { echo "missing $SRC/system/root_x86.img"; exit 1; }
BOOT_IMAGE=${BOOT_IMAGE:-$SRC/system/initramfs.img}
if [ ! -f "$BOOT_IMAGE" ]; then
    echo "WARNING: $BOOT_IMAGE missing; falling back to full rootfs as boot image" >&2
    BOOT_IMAGE="$SRC/system/root_x86.img"
fi

echo "== 1. shared EwokOS files -> $BOOTDIR =="
mkdir -p "$BOOTDIR"
cp "$SRC/kernel/boot/uefi/BOOTX64.EFI" "$BOOTDIR/BOOTX64.EFI"
cp "$SRC/kernel/kernel.elf" "$BOOTDIR/KERNEL.ELF"
cp "$BOOT_IMAGE" "$BOOTDIR/ROOTFS.IMG"
sync
ls -la "$BOOTDIR"

echo "== 2. GRUB menuentries (default stays Linux) =="
[ ! -f /etc/grub.d/40_ewokos ] || cp -a /etc/grub.d/40_ewokos "/etc/40_ewokos.bak.$(date +%Y%m%d-%H%M%S)"
cat > /etc/grub.d/40_ewokos <<'EOF'
#!/bin/sh
exec tail -n +3 $0
# EwokOS: both entries boot the same files under \EFI\ewokos on the ESP.
menuentry 'EwokOS (GRUB multiboot2)' --class ewokos {
    insmod part_gpt
    insmod fat
    insmod multiboot2
    set root='hd0,gpt1'
    multiboot2 /EFI/ewokos/KERNEL.ELF
    module2 /EFI/ewokos/ROOTFS.IMG
}
menuentry 'EwokOS (UEFI stub chainload)' --class ewokos {
    insmod part_gpt
    insmod fat
    insmod chain
    set root='hd0,gpt1'
    chainloader /EFI/ewokos/BOOTX64.EFI
}
EOF
chmod +x /etc/grub.d/40_ewokos

# 让菜单可见以便手工选择；默认项不变(0=Linux)
if [ -f /etc/default/grub ]; then
    cp -n /etc/default/grub /etc/default/grub.bak.ewokos || true
    sed -i 's/^GRUB_TIMEOUT_STYLE=.*/GRUB_TIMEOUT_STYLE=menu/' /etc/default/grub
    sed -i 's/^GRUB_TIMEOUT=.*/GRUB_TIMEOUT=5/' /etc/default/grub
    grep -q '^GRUB_TIMEOUT_STYLE=' /etc/default/grub || echo 'GRUB_TIMEOUT_STYLE=menu' >> /etc/default/grub
    grep -q '^GRUB_TIMEOUT=' /etc/default/grub || echo 'GRUB_TIMEOUT=5' >> /etc/default/grub
fi
update-grub

if [ "${1:-}" = "--format" ]; then
    echo "== 3. system -> dedicated partition $PART (ext3) =="
    echo "WARNING: this ERASES $PART"; sleep 3
    umount "$MNT" 2>/dev/null || true
    mkfs.ext3 -F -O ^64bit,dir_index,has_journal,ext_attr "$PART"
    mkdir -p "$MNT"
    mount "$PART" "$MNT"
    # 把完整 rootfs (root_x86.img) 的内容铺到专用分区作为持久 NVMe rootfs
    python3 - "$SRC/system/root_x86.img" "$MNT" <<'PY'
import sys, os, subprocess, tempfile
img, mnt = sys.argv[1], sys.argv[2]
# 用 debugfs 逐文件导出 ext3 镜像内容到挂载点
with tempfile.TemporaryDirectory() as td:
    subprocess.run(["debugfs", "-R", "rdump / " + td, img], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["cp", "-a", td + "/.", mnt + "/"], check=True)
PY
    sync
    echo "system populated on $PART"
    # p2 is EwokOS's ext3 system; let Linux auto-mount it at /mnt/ewokos using
    # its CURRENT UUID + nofail (old UUID / mount failure must not drop boot).
    NU=$(blkid -s UUID -o value "$PART")
    NT=$(blkid -s TYPE -o value "$PART")
    if [ -n "$NU" ]; then
        cp /etc/fstab /etc/fstab.bak.ewokos
        sed -i '/[[:space:]]\/mnt\/ewokos[[:space:]]/d' /etc/fstab
        sed -i '/^#.*[[:space:]]\/mnt\/ewokos[[:space:]]/d' /etc/fstab
        echo "UUID=$NU $MNT $NT defaults,nofail 0 2" >> /etc/fstab
        mkdir -p "$MNT"
        mount "$MNT" 2>/dev/null || true
        echo "fstab: auto-mount $MNT uuid=$NU type=$NT nofail"
    fi
fi

echo "== done =="
echo "reboot and pick 'EwokOS (GRUB multiboot2)' or 'EwokOS (UEFI stub chainload)' (default=Linux)."