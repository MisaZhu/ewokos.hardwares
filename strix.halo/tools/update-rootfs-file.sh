#!/bin/sh
# Atomically replace one file inside an ext2/ext3 EwokOS ramdisk image
# (initrd.img / ROOTFS.IMG) so a rebuilt driver can be tested without
# touching the kernel or rebuilding the whole rootfs.
#
#   ./update-rootfs-file.sh <image> <host-file> <guest-path> [mode]
#
# The image must not be mounted or in use. The original is replaced only
# after debugfs write and byte-for-byte readback succeed.
set -eu

if [ $# -lt 3 ] || [ $# -gt 4 ]; then
    echo "usage: $0 <image> <host-file> <guest-path> [mode]" >&2
    exit 2
fi

image=$1
host=$2
guest=$3
mode=${4:-0100755}

[ -f "$image" ] && [ ! -L "$image" ] || { echo "not a regular image: $image" >&2; exit 1; }
[ -f "$host" ] && [ ! -L "$host" ] || { echo "not a regular host file: $host" >&2; exit 1; }
case "$guest" in
    /*) ;;
    *) echo "guest path must be absolute" >&2; exit 1 ;;
esac
case "$guest" in
    *[[:space:]\"\\]*) echo "guest path contains unsupported characters" >&2; exit 1 ;;
esac
case "$mode" in
    0[0-7][0-7][0-7][0-7][0-7][0-7]) ;;
    *) echo "mode must be an octal 0100644/0100755 style value" >&2; exit 1 ;;
esac
command -v debugfs >/dev/null 2>&1 || { echo "debugfs is required" >&2; exit 1; }

tmp="${image}.update.$$"
check="${image}.check.$$"
trap 'rm -f "$tmp" "$check"' EXIT HUP INT TERM
cp -p "$image" "$tmp"

if debugfs -R "stat \"$guest\"" "$tmp" >/dev/null 2>&1; then
    debugfs -w -R "rm \"$guest\"" "$tmp" >/dev/null
fi
debugfs -w -R "write \"$host\" \"$guest\"" "$tmp" >/dev/null
debugfs -w -R "sif \"$guest\" mode $mode" "$tmp" >/dev/null
debugfs -w -R "sif \"$guest\" uid 0" "$tmp" >/dev/null
debugfs -w -R "sif \"$guest\" gid 0" "$tmp" >/dev/null
debugfs -R "dump \"$guest\" \"$check\"" "$tmp" >/dev/null
cmp -s "$host" "$check"
mv -f "$tmp" "$image"
rm -f "$check"
trap - EXIT HUP INT TERM
echo "updated $guest in $image"
