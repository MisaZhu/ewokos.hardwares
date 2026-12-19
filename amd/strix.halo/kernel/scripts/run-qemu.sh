#!/bin/bash
# Headless boot of the strix.halo disk image.
#
# usage: run-qemu.sh [bios|uefi] [kvm|tcg] [extra qemu args...]
#
# Serial goes to a log file and the HMP monitor to a unix socket, so a boot can
# be driven and inspected without a display.  The board's qemu etc profile puts
# login on /dev/tty0 (serial); the basic profile puts it on VGA instead.
set -u
cd "$(dirname "$0")/.."

MODE=${1:-bios}
ACCEL=${2:-kvm}
shift 2 2>/dev/null || shift $# 

OUT=${OUT:-/tmp/strix-qemu}
mkdir -p "$OUT"
DISK=${DISK:-kernel.hdd}
SMP=${SMP:-8}
MEM=${MEM:-2048}

# Stop a previous instance without matching this script's own command line.
pkill -f '[q]emu-system-x86_64.*strix-qemu' 2>/dev/null
sleep 1

if [ "$ACCEL" = kvm ]; then
    ACC="-accel kvm -cpu ${CPU:-host}"
else
    ACC="-accel tcg -cpu ${CPU:-EPYC-Genoa}"
fi

FW=""
if [ "$MODE" = uefi ]; then
    MACHINE=${MACHINE:-q35}
    OVMF=${OVMF:-$(ls /usr/share/OVMF/OVMF_CODE_4M.fd /opt/homebrew/share/qemu/edk2-x86_64-code.fd 2>/dev/null | head -1)}
    cp -f "$OVMF" "$OUT/OVMF.fd"
    FW="-drive if=pflash,format=raw,file=$OUT/OVMF.fd,readonly=on"
    DISKARGS="-drive file=$DISK,format=raw,if=none,id=hd0 -device ich9-ahci,id=ahci0 -device ide-hd,drive=hd0,bus=ahci0.0,bootindex=1"
elif [ "$MODE" = nvme ]; then
    # Boot the same disk through the kernel's NVMe fallback (no IDE/AHCI at
    # all), which is the path a Strix Halo box has to take: it has no SATA.
    MACHINE=${MACHINE:-q35}
    DISKARGS="-drive file=$DISK,format=raw,if=none,id=nvdrv -device nvme,id=nv0,serial=ewok0 -device nvme-ns,bus=nv0,drive=nvdrv,bootindex=1"
elif [ "$MODE" = uefi-nvme ]; then
    MACHINE=${MACHINE:-q35}
    OVMF=${OVMF:-$(ls /usr/share/OVMF/OVMF_CODE_4M.fd /opt/homebrew/share/qemu/edk2-x86_64-code.fd 2>/dev/null | head -1)}
    cp -f "$OVMF" "$OUT/OVMF.fd"
    FW="-drive if=pflash,format=raw,file=$OUT/OVMF.fd,readonly=on"
    DISKARGS="-drive file=$DISK,format=raw,if=none,id=nvdrv -device nvme,id=nv0,serial=ewok0 -device nvme-ns,bus=nv0,drive=nvdrv,bootindex=1"
else
    # BIOS path uses legacy IDE, which only the pc machine provides.
    MACHINE=${MACHINE:-pc}
    DISKARGS="-boot c -drive file=$DISK,format=raw,if=ide,index=0,media=disk"
fi

rm -f "$OUT/serial.log" "$OUT/mon.sock" "$OUT/serial.sock"
# xHCI + HID: the xwin profile drives the keyboard/mouse through usbhostd,
# so a GUI boot needs a controller and devices behind it.
USBARGS=${USBARGS--device qemu-xhci,id=xhci0 -device usb-kbd,bus=xhci0.0 -device usb-mouse,bus=xhci0.0}
# rtl8139 is the NIC the board's bsp_eth drives; hostfwd lets the host reach
# the guest's sshd/telnetd to prove the network path end to end.
NETARGS=${NETARGS--netdev user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::2223-:23 -device rtl8139,netdev=net0}
# Optional SD card behind an SDHCI host (SDIMG=/path/to/sd.img).
SDARGS=""
if [ -n "${SDIMG:-}" ]; then
    SDARGS="-device sdhci-pci,id=sdhci0 -drive if=none,file=$SDIMG,format=raw,id=sd0 -device sd-card,drive=sd0"
fi
setsid nohup qemu-system-x86_64 $ACC -M "$MACHINE" -m "$MEM" -smp "$SMP" \
    -display none \
    -chardev "socket,id=ser0,path=$OUT/serial.sock,server=on,wait=off,logfile=$OUT/serial.log" \
    -serial chardev:ser0 \
    -monitor "unix:$OUT/mon.sock,server,nowait" \
    -qmp "unix:$OUT/qmp.sock,server,nowait" \
    -no-reboot -no-shutdown $FW $DISKARGS $USBARGS $NETARGS $SDARGS "$@" > "$OUT/qemu.out" 2>&1 < /dev/null &

echo "launched: mode=$MODE accel=$ACCEL smp=$SMP mem=$MEM disk=$DISK"
echo "serial:   $OUT/serial.log  (interactive: $OUT/serial.sock)"
echo "monitor:  $OUT/mon.sock"