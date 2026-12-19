#!/bin/bash
# fix-fstab-ewokos.sh — 让 Linux 启动后自动挂载 EwokOS 专用分区 /mnt/ewokos。
# 用分区当前真实 UUID + 真实 fs 类型 + nofail（挂载失败不再掉 emergency）。
# 用法: sudo ./fix-fstab-ewokos.sh
set -euo pipefail
PART=${PART:-/dev/nvme0n1p2}
MNT=${MNT:-/mnt/ewokos}

[ "$(id -u)" = 0 ] || { echo "must run as root (sudo)"; exit 1; }

UUID=$(blkid -s UUID -o value "$PART")
TYPE=$(blkid -s TYPE -o value "$PART")
[ -n "$UUID" ] || { echo "cannot read UUID of $PART"; exit 1; }
echo "part=$PART uuid=$UUID type=$TYPE"

cp /etc/fstab /etc/fstab.bak.ewokos.$(date +%s)
# drop any previous ewokos mount lines (active or commented)
sed -i '/[[:space:]]\/mnt\/ewokos[[:space:]]/d' /etc/fstab
sed -i '/^#.*[[:space:]]\/mnt\/ewokos[[:space:]]/d' /etc/fstab
echo "UUID=$UUID $MNT $TYPE defaults,nofail 0 2" >> /etc/fstab
mkdir -p "$MNT"
mount "$MNT" && echo "mounted $MNT ($TYPE)" || echo "mount failed (nofail keeps boot safe)"
grep -n "ewokos" /etc/fstab
echo "done; reboot will auto-mount $MNT"