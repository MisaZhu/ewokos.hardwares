# MTT E300 self-root xwin desktop profile.
#
# /etc/init.ramfs.rd has already brought up timerd/piped/ramfsd/nulld/logd,
# GEM networking and the USB HID stack (hid_keybd /dev/keyb0, hid_moused
# /dev/mouse0).  This profile brings up the display stack, g2dd (shared 2D
# daemon), the X server and the misa desktop session.  The serial tty0 shell
# stays available for maintenance alongside the graphical desktop.
@/bin/bgrun /sbin/sudod

@/bin/ipcserv /drivers/e300/g2dd /dev/g2d
@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/e300/fbdisplayd /dev/disp0
@/bin/ipcserv /drivers/fontd
@/bin/load_font

@/bin/ipcserv /drivers/e300/uartd /dev/tty0
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0

@/bin/ipcserv /drivers/xserverd /dev/x
@/bin/bgrun /sbin/x/xmouse /dev/mouse0
@/bin/bgrun /sbin/x/xim_none /dev/keyb0
@/bin/bgrun /bin/x/xsession misa
#@/bin/bgrun /bin/gpucube  # GPU owned by g2dd for portablegl offload
@/bin/sleep 100000000
