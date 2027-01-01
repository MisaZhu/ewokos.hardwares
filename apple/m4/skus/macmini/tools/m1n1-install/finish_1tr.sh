#!/bin/sh
# Mac mini M4 (j773g) paired-1TR finalization for direct m1n1 install.
# Run from Recovery Terminal or the Finish Installation.app launcher:
#   finish_1tr.sh --check
#   finish_1tr.sh --apply
set -eu
umask 077

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
CONFIG="$SCRIPT_DIR/finish-1tr.env"
MODE='--check'
AUTO=0
while [ "$#" -gt 0 ]; do
    case "$1" in
        --check) MODE='--check'; shift ;;
        --apply) MODE='--apply'; shift ;;
        --yes) AUTO=1; shift ;;
        --config)
            [ "$#" -ge 2 ] || { echo "STOP: --config requires a path" >&2; exit 2; }
            CONFIG="$2"; shift 2 ;;
        --help)
            echo "Usage: $0 [--check|--apply] [--yes] [--config /path/finish-1tr.env]"
            echo "Run from paired 1TR Recovery as root. Registers m1n1 boot object; no reboot."
            exit 0 ;;
        *) echo "STOP: unknown argument $1" >&2; exit 2 ;;
    esac
done

stop() {
    printf 'STOP: %s\nDo not retry, reboot, or run the modified Finish Installation.app.\n' "$*" >&2
    exit 1
}

[ -f "$CONFIG" ] && [ ! -L "$CONFIG" ] || stop "Missing finish-1tr.env at $CONFIG"
. "$CONFIG"
for key in VOLUME_NAME VGID SYSTEM_UUID PREBOOT_UUID BOOT_SHA OWNER; do
    eval "value=\${$key:-}"
    [ -n "$value" ] || stop "Missing $key in $CONFIG"
done
ISC_UUID="${ISC_UUID:-}"

[ "$(/usr/bin/id -u)" = 0 ] || stop 'Use the Recovery root terminal'
MODEL="$(/usr/sbin/sysctl -n hw.model 2>/dev/null || true)"
case "$MODEL" in
    Mac16,1|Mac16,10) ;;
    *) stop "Unexpected model: $MODEL" ;;
esac
[ "$(/usr/sbin/sysctl -n hw.osenvironment 2>/dev/null || true)" = "recoveryos" ] || stop 'Not in Recovery'
OSVER=$(/usr/bin/sw_vers -productVersion)
OSMAJOR=${OSVER%%.*}
case "$OSMAJOR" in ''|*[!0-9]*) stop "Cannot parse Recovery version $OSVER" ;; esac
[ "$OSMAJOR" -ge 26 ] || stop "Recovery too old: $OSVER"
printf 'Recovery version: %s (model %s)\n' "$OSVER" "$MODEL"

POLICY=$(/usr/bin/bputil -d -v "$VGID") || stop 'Cannot read boot policy'
case "$POLICY" in *'one true recoveryOS'*) ;; *) stop 'Not in 1TR' ;; esac
case "$POLICY" in *': Paired'*) ;; *) stop 'Recovery is not paired to the target system' ;; esac
case "$POLICY" in *'Pairing Integrity'*': Valid'*) ;; *) stop 'Pairing integrity is not valid' ;; esac
DISABLED=0
REGISTERED=0
while IFS= read -r line; do
    case "$line" in *'Kernel CTRR Status:'*'Disabled'*) DISABLED=1 ;; esac
    case "$line" in
        *'(coih):'*absent*) ;;
        *'(coih):'*) REGISTERED=1 ;;
    esac
done <<EOF
$POLICY
EOF
[ "$REGISTERED" = 0 ] || stop 'A custom boot object is already registered; inspect before rerunning'
PERMISSIVE=0
case "$POLICY" in *'Permissive'*) PERMISSIVE=1 ;; esac

/usr/sbin/diskutil mount "$SYSTEM_UUID" >/dev/null || stop 'Cannot mount target System volume'
SYS=$(/usr/sbin/diskutil info -plist "$SYSTEM_UUID" | /usr/bin/plutil -extract MountPoint raw -o - -)
[ -n "$SYS" ] && [ -d "$SYS" ] || stop 'Target System mount point missing'
SYSVGID=$(/usr/sbin/diskutil info -plist "$SYS" | /usr/bin/plutil -extract APFSVolumeGroupID raw -o - -)
[ "$SYSVGID" = "$VGID" ] || stop "Mounted system belongs to another volume group ($SYSVGID != $VGID)"
OBJ="$SYS/Finish Installation.app/Contents/Resources/boot.bin"
[ -f "$OBJ" ] && [ ! -L "$OBJ" ] || stop 'Boot object missing or linked'
if [ -x /sbin/sha256sum ]; then
    HASH=$(/sbin/sha256sum "$OBJ" | /usr/bin/awk '{print $1}')
elif [ -x /usr/bin/shasum ]; then
    HASH=$(/usr/bin/shasum -a 256 "$OBJ" | /usr/bin/awk '{print $1}')
else
    stop 'Neither /sbin/sha256sum nor /usr/bin/shasum is available'
fi
[ "$HASH" = "$BOOT_SHA" ] || stop "Boot object checksum differs ($HASH != $BOOT_SHA)"
DISABLED_VERSION="$SYS/System/Library/CoreServices/SystemVersion-disabled.plist"
ENABLED_VERSION="$SYS/System/Library/CoreServices/SystemVersion.plist"
MEDIA="$SYS/.IAPhysicalMedia"
DISABLED_MEDIA="$SYS/IAPhysicalMedia-disabled.plist"
[ -f "$DISABLED_VERSION" ] && [ ! -e "$ENABLED_VERSION" ] || stop 'Unexpected SystemVersion markers'
[ -f "$MEDIA" ] && [ ! -e "$DISABLED_MEDIA" ] || stop 'Unexpected .IAPhysicalMedia markers'
[ ! -e "$SYS/finish-attempt.txt" ] && [ ! -L "$SYS/finish-attempt.txt" ] || stop 'A prior finish attempt needs review'

if [ "$MODE" = '--check' ]; then
    if [ "$PERMISSIVE" = 1 ] && [ "$DISABLED" = 1 ]; then
        printf 'CHECK_OK: paired 1TR, permissive policy, boot object and markers verified.\n'
    elif [ "$PERMISSIVE" = 1 ]; then
        stop 'Policy is permissive but Kernel CTRR is still enabled'
    else
        printf 'CHECK_OK: paired 1TR, boot object and markers verified; policy is not permissive yet (apply will run bputil -nc).\n'
    fi
    exit 0
fi

if [ "$AUTO" != 1 ]; then
    printf 'Register m1n1 for EwokOS (macOS is not modified).\n'
    while :; do
        printf 'Continue? [y/n] '
        IFS= read -r ans </dev/tty || ans=''
        case "$ans" in
            [yY]|[yY][eE][sS]) break ;;
            [nN]|[nN][oO]) stop 'Cancelled by user' ;;
            *) printf 'Please answer y or n.\n' ;;
        esac
    done
fi

if [ "$PERMISSIVE" != 1 ] || [ "$DISABLED" != 1 ]; then
    printf 'Setting permissive boot policy with bputil -nc (owner %s password may be requested)...\n' "$OWNER"
    n=0
    until /usr/bin/bputil -nc -v "$VGID"; do
        n=$((n+1))
        [ "$n" -lt 5 ] || stop 'bputil -nc failed 5 times; policy unchanged or needs review'
        printf 'bputil -nc failed (wrong password?). Retrying (%s/5)...\n' "$n"
    done
    POLICY=$(/usr/bin/bputil -d -v "$VGID") || stop 'Cannot re-read policy after bputil -nc'
    case "$POLICY" in *'Permissive'*) ;; *) stop 'Policy is still not permissive after bputil -nc' ;; esac
    DISABLED=0
    while IFS= read -r line; do
        case "$line" in *'Kernel CTRR Status:'*'Disabled'*) DISABLED=1 ;; esac
    done <<EOF
$POLICY
EOF
    [ "$DISABLED" = 1 ] || stop 'Kernel CTRR remains enabled after bputil -nc'
fi

/sbin/mount -u -w "$SYS" || stop 'Cannot remount target System volume writable'
(set -C; printf 'started\n' > "$SYS/finish-attempt.txt") || stop 'Cannot create attempt record'
trap 'printf "STOP: finish did not complete. Preserve finish-attempt.txt; do not retry or reboot.\n" >&2' EXIT

if [ -n "$ISC_UUID" ] && [ -d "/System/Volumes/iSCPreboot/$VGID/boot" ]; then
    /usr/sbin/diskutil mount "$PREBOOT_UUID" >/dev/null || stop 'Cannot mount target Preboot volume'
    PRE=$(/usr/sbin/diskutil info -plist "$PREBOOT_UUID" | /usr/bin/plutil -extract MountPoint raw -o - -)
    [ -n "$PRE" ] && [ -d "$PRE/$VGID/var" ] || stop 'Target authentication records missing'
    /bin/mkdir -p "/System/Volumes/iSCPreboot/$VGID/var"
    /bin/cp -R "$PRE/$VGID/var/." "/System/Volumes/iSCPreboot/$VGID/var/"
fi

/usr/bin/kmutil configure-boot -c "$OBJ" --raw --entry-point 2048 --lowest-virtual-address 0 -v "$SYS"
POLICY=$(/usr/bin/bputil -d -v "$VGID")
REGISTERED=0
while IFS= read -r line; do
    case "$line" in
        *'(coih):'*absent*) ;;
        *'(coih):'*) REGISTERED=1 ;;
    esac
done <<EOF
$POLICY
EOF
[ "$REGISTERED" = 1 ] || stop 'kmutil returned but custom boot registration is absent'
/bin/mv "$DISABLED_VERSION" "$ENABLED_VERSION"
/bin/mv "$MEDIA" "$DISABLED_MEDIA"
/bin/sync
printf 'complete\n' > "$SYS/finish-attempt.txt"
/bin/sync
trap - EXIT
printf '%s\n' "$POLICY"
printf 'FINISH_OK: m1n1 boot object registered for %s; no reboot performed.\n' "$VOLUME_NAME"
