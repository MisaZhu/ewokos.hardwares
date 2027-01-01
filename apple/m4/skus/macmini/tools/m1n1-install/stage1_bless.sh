#!/bin/sh
# Local macOS finalize of direct-m1n1 stage1: set the EwokOS stub as the default
# startup volume (Volume Owner password required) and hide SystemVersion.plist.
# Run from a LOCAL Terminal window (needs /dev/tty), after stage1_install.pl:
#   sudo $HOME/ewokos-m1n1-install/stage1_bless.sh   # stage1 workdir
set -eu
umask 077

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
CONFIG="$SCRIPT_DIR/stage1.env"
if [ "$#" -ge 1 ] && [ "$1" = '--config' ]; then
    [ "$#" -ge 2 ] || { echo "STOP: --config requires a path" >&2; exit 2; }
    CONFIG="$2"
fi

stop() { printf 'STOP: %s\n' "$*" >&2; exit 1; }
[ -f "$CONFIG" ] && [ ! -L "$CONFIG" ] || stop "Missing $CONFIG"
. "$CONFIG"
for key in VOLUME_NAME VGID SYSTEM_UUID OWNER; do
    eval "value=\${$key:-}"
    [ -n "$value" ] || stop "Missing $key in $CONFIG"
done

[ "$(/usr/bin/id -u)" = 0 ] || stop 'Run with sudo from the local macOS terminal'
if [ ! -r /dev/tty ] || [ ! -w /dev/tty ]; then
    stop 'A local interactive /dev/tty is required (do not run via plain SSH)'
fi

/usr/sbin/diskutil mount "$SYSTEM_UUID" >/dev/null || stop 'Cannot mount EwokOS System volume'
if [ -n "${PREBOOT_UUID:-}" ]; then
    /usr/sbin/diskutil mount "$PREBOOT_UUID" >/dev/null || stop 'Cannot mount EwokOS Preboot volume'
fi
SYS=$(/usr/sbin/diskutil info -plist "$SYSTEM_UUID" | /usr/bin/plutil -extract MountPoint raw -o - -)
[ -n "$SYS" ] && [ -d "$SYS" ] || stop 'System mount point missing'
SYSDEV=$(/usr/sbin/diskutil info -plist "$SYSTEM_UUID" | /usr/bin/plutil -extract DeviceIdentifier raw -o - -)
SYSVGID=$(/usr/sbin/diskutil info -plist "$SYS" | /usr/bin/plutil -extract APFSVolumeGroupID raw -o - -)
[ "$SYSVGID" = "$VGID" ] || stop "System volume group mismatch ($SYSVGID != $VGID)"

ENABLED="$SYS/System/Library/CoreServices/SystemVersion.plist"
DISABLED="$SYS/System/Library/CoreServices/SystemVersion-disabled.plist"
MEDIA="$SYS/.IAPhysicalMedia"
[ -f "$ENABLED" ] || stop 'SystemVersion.plist is missing (stage1 not staged or already blessed)'
[ ! -e "$DISABLED" ] || stop 'SystemVersion-disabled.plist already exists'
[ -f "$MEDIA" ] || stop '.IAPhysicalMedia is missing'
if [ -L "$SYS/restore" ]; then
    RST=$(/usr/bin/readlink "$SYS/restore")
    [ -d "$RST" ] || stop "System restore symlink target missing: $RST (Preboot not mounted?)"
fi

printf 'This sets %s as the default startup volume and hides SystemVersion.plist.\n' "$VOLUME_NAME"
attempt=0
while :; do
    attempt=$((attempt+1))
    printf 'Volume Owner short username [%s]: ' "$OWNER"
    IFS= read -r input_user </dev/tty || true
    [ -n "$input_user" ] && OWNER="$input_user"
    password=''
    while [ -z "$password" ]; do
        printf 'Volume Owner password (not echoed): '
        stty -echo </dev/tty
        IFS= read -r password </dev/tty || true
        stty echo </dev/tty
        printf '\n'
        [ -n "$password" ] || printf 'Empty password; re-enter.\n'
    done
    if printf '%s' "$password" | /usr/sbin/bless --setBoot --device "/dev/$SYSDEV" --user "$OWNER" --stdinpass; then
        unset password
        break
    fi
    unset password
    [ "$attempt" -lt 5 ] || stop 'bless failed 5 times; check the Volume Owner username/password'
    printf 'bless failed (wrong username/password?). Please re-enter.\n'
done

BOOTVOL=$(/usr/sbin/nvram -p 2>/dev/null | /usr/bin/sed -n 's/^boot-volume[[:space:]]*//p' | head -1)
SEL=$(printf '%s' "$BOOTVOL" | /usr/bin/awk -F: '{print $NF}')
if [ "$(printf '%s' "$SEL" | /usr/bin/tr '[:upper:]' '[:lower:]')" != "$(printf '%s' "$VGID" | /usr/bin/tr '[:upper:]' '[:lower:]')" ]; then
    stop "bless returned but default boot volume group is $SEL (expected $VGID)"
fi

/bin/mv "$ENABLED" "$DISABLED"
/bin/sync
printf 'BLESS_OK: default startup volume group=%s\n' "$SEL"
printf 'Next: shut down, wait 20s, hold Touch ID/power until startup options, choose %s,\n' "$VOLUME_NAME"
printf 'then run finish_1tr.sh --check/--apply in the paired Recovery terminal.\n'
