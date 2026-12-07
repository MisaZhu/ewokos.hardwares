# Orin Nano persistent-rootfs console profile (packed as /etc/init.rd).
#
# Runs after switchroot when kernel.conf selects rootfs=sd.  The boot RAMFS
# profile deliberately starts no console daemon, so uartd/sessiond/session
# start exactly once here (root/root login on the J14 debug UART, 115200 8N1).
# Core services (timerd/piped/ramfsd/nulld) are started again because the
# RAMFS-phase instances belong to the boot image, not to the persistent root.
@/bin/ipcserv /drivers/orin.nano/uartd         /dev/tty0
@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/piped           /dev/pipe0
@/bin/ipcserv /drivers/ramfsd          /tmp
@/bin/ipcserv /drivers/nulld           /dev/null
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0

# GPU: the boot RAMFS profile already starts the resident gpud; whether that
# instance survives switchroot is unverified.  Start it here only if
# `ps` shows no gpud after login:
# @/bin/ipcserv /drivers/orin.nano/gpud /dev/gpu
