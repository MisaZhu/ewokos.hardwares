# QEMU 回归 profile: 串口控制台 (/dev/tty0), 无头可自动化验收。
# 真机用 etc/basic (VGA/GOP) —— Strix Halo 无 16550, 串口台只会收到悬空 RX 噪声。
@/bin/ipcserv /drivers/strix.halo/ttyd /dev/tty0

@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/piped  /dev/pipe0
@/bin/ipcserv /drivers/ramfsd /tmp
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /sbin/sessiond

@/bin/ipcserv /drivers/strix.halo/vgacond /dev/vga0

@/bin/bgrun /drivers/strix.halo/nvmefsd /mnt/nvme

@/bin/bgrun /bin/session -r -t /dev/tty0