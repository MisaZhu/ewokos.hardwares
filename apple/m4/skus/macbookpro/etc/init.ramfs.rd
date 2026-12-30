# Apple M4 MacBook Pro boot RAMFS profile.  /sbin/init runs this before selecting the
# persistent rootfs; the normal desktop profile starts after switchroot.
@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/ramfsd /tmp
# Serial rescue console survives switchroot, so a stalled persistent profile
# can still be probed interactively on /dev/tty0.
@/bin/ipcserv /drivers/macbookpro.m4/ttyd /dev/tty0
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0
