#!/bin/sh
# Install the strix.halo UEFI boot artifacts onto the machine's ESP.
#
# THIS REPLACES THE BOOT PATH OF A LIVE MACHINE.  Run it manually with sudo
# only when you intend to boot EwokOS on bare metal, and keep a way back to
# the installed OS (boot menu / live USB).  It does NOT reboot.
#
#   sudo ./install-esp.sh [esp-mount-point]     (default /boot/efi)
#
# Layout written:
#   <esp>/EFI/BOOT/BOOTX64.EFI   fallback removable path (firmware boot menu)
#   <esp>/EFI/ewokos/BOOTX64.EFI + KERNEL.ELF + ROOTFS.IMG
# The stub reads KERNEL.ELF and ROOTFS.IMG from the same volume it was
# loaded from, so keep all three together.
set -eu
cd "$(dirname "$0")/.."

ESP=${1:-/boot/efi}
DIST=${DIST:-$HOME/ewokos/dist}

[ -d "$DIST/EFI/BOOT" ] || { echo "missing $DIST/EFI/BOOT (build first)"; exit 1; }
[ -d "$ESP/EFI" ] || { echo "$ESP does not look like a mounted ESP"; exit 1; }

# The stub locates the kernel entry through the uefi_header symbol in .symtab.
# The linker merges the .uefi input section into .init, so its section-header
# fallback cannot rescue a stripped kernel either and the boot aborts with
# "FATAL: uefi entry not found" (seen with a stripped dist/KERNEL.ELF).
if command -v readelf >/dev/null 2>&1 &&
        ! readelf -s "$DIST/KERNEL.ELF" 2>/dev/null | grep -q uefi_header; then
    echo "ERROR: $DIST/KERNEL.ELF has no uefi_header symbol (stripped?)" >&2
    echo "       the UEFI stub would abort with 'uefi entry not found';" >&2
    echo "       copy the unstripped kernel/kernel.elf into $DIST first" >&2
    exit 1
fi

# The stub copies ROOTFS.IMG into RAM and caps it at ROOTFS_MAX_PHYS
# (kernel/boot/uefi/main.c, 0x1FFFFFFF = 512MB-1, "ramdisk 须在其内"). A
# ROOTFS_MB=512 image is exactly 512MB and is silently refused, leaving the
# kernel with no ramdisk root. Use `make sd ROOTFS_MB=256` (the staging is
# ~157MB).
ROOTFS_BYTES=$(stat -c %s "$DIST/ROOTFS.IMG" 2>/dev/null || stat -f %z "$DIST/ROOTFS.IMG")
if [ "$ROOTFS_BYTES" -gt 536870911 ]; then
    echo "ERROR: $DIST/ROOTFS.IMG is $ROOTFS_BYTES bytes (> 512MB-1)" >&2
    echo "       the UEFI stub refuses it (ROOTFS_MAX_PHYS) and the kernel" >&2
    echo "       gets no ramdisk root; rebuild with ROOTFS_MB=256" >&2
    exit 1
fi

mkdir -p "$ESP/EFI/ewokos"
cp "$DIST/EFI/BOOT/BOOTX64.EFI" "$ESP/EFI/BOOT/BOOTX64.EFI"
cp "$DIST/EFI/BOOT/BOOTX64.EFI" "$ESP/EFI/ewokos/BOOTX64.EFI"
cp "$DIST/KERNEL.ELF"           "$ESP/EFI/ewokos/KERNEL.ELF"
cp "$DIST/ROOTFS.IMG"           "$ESP/EFI/ewokos/ROOTFS.IMG"
sync

echo "installed to $ESP/EFI/ewokos (and fallback EFI/BOOT/BOOTX64.EFI)"
if command -v efibootmgr >/dev/null 2>&1; then
    echo "optional boot entry (review disk/partition first):"
    echo "  efibootmgr -c -d /dev/nvme0n1 -p 1 -L EwokOS -l '\\EFI\\ewokos\\BOOTX64.EFI'"
fi
echo "reboot and select the EwokOS / removable UEFI entry to try bare metal."