#!/bin/bash
# Build the Strix Halo bootstrap initramfs (ext3, read-only rootfs image).
# The image carries only init/core/vfsd/sdfsd/switchroot and the minimal
# userland needed by /etc/init.ramfs.rd before switching to the persistent
# NVMe rootfs.  Usage: mkinitramfs.sh ROOTFS_STAGING OUT [SIZE_MB]
set -euo pipefail

if [ $# -lt 2 ]; then
    echo "usage: $0 ROOTFS_STAGING OUT [SIZE_MB]" >&2
    exit 2
fi
ROOTFS=$1
OUT=$2
SIZE_MB=${3:-16}
HERE=$(cd "$(dirname "$0")" && pwd)

if [ ! -f "$ROOTFS/sbin/init" ]; then
    echo "ERROR: missing staging rootfs at $ROOTFS (run system build first)" >&2
    exit 1
fi
if [ ! -f "$ROOTFS/etc/init.ramfs.rd" ]; then
    echo "ERROR: missing $ROOTFS/etc/init.ramfs.rd (build with PROFILE=xwin)" >&2
    exit 1
fi
if ! grep -Eq '^[[:space:]]*rootfs[[:space:]]*=[[:space:]]*nvme' \
        "$ROOTFS/etc/kernel/kernel.conf"; then
    echo "ERROR: $ROOTFS/etc/kernel/kernel.conf does not select rootfs = nvme" >&2
    exit 1
fi

STAGE=$(mktemp -d "${TMPDIR:-/tmp}/strix-initramfs.XXXXXX")
trap 'rm -rf "$STAGE"' EXIT

copy_file() {
    local rel=$1
    if [ ! -f "$ROOTFS/$rel" ]; then
        echo "ERROR: missing bootstrap file $ROOTFS/$rel" >&2
        exit 1
    fi
    mkdir -p "$STAGE/$(dirname "$rel")"
    cp -p "$ROOTFS/$rel" "$STAGE/$rel"
}

FILES="etc/kernel/kernel.conf
etc/passwd
etc/group
etc/init.ramfs.rd
sbin/init
sbin/core
sbin/vfsd
sbin/sdfsd
sbin/switchroot
sbin/sessiond
bin/ipcserv
bin/shell
bin/login
bin/session
bin/bgrun
drivers/timerd
drivers/piped
drivers/ramfsd
drivers/nulld"
for f in $FILES; do
    copy_file "$f"
done
if [ -f "$ROOTFS/etc/shadow" ]; then
    copy_file etc/shadow
fi
# Optional rescue serial daemon (built only for PROFILE=qemu; Strix Halo has
# no UART on the default hardware profile).
if [ -f "$ROOTFS/drivers/strix.halo/ttyd" ]; then
    copy_file drivers/strix.halo/ttyd
fi

python3 "$HERE/mkimage.py" rootfs "$STAGE" "$OUT" "$SIZE_MB" ext3
echo "bootstrap initramfs created: $OUT ($SIZE_MB MB)"
