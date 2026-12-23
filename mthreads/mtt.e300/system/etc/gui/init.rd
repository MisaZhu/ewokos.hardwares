# E300 self-root display profile: serial console + DP0 framebuffer console.
@/bin/ipcserv /drivers/e300/g2dd /dev/g2d
@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/e300/fbdisplayd /dev/disp0
@/bin/ipcserv /drivers/fontd
@/bin/load_font
@/bin/ipcserv /drivers/consoled
@set_stdio /dev/console0

@/bin/ipcserv /drivers/e300/uartd /dev/tty0
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0
@/bin/bgrun /bin/session -r -t /dev/console0
@/bin/sleep 100000000
