@/bin/ipcserv /drivers/k3/k3_uartd /dev/tty0
@/bin/ipcserv /drivers/k3/net /dev/eth0

$

@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /drivers/piped /dev/pipe0
@/bin/ipcserv /drivers/ramfsd /tmp

@/bin/bgrun /bin/session -r
