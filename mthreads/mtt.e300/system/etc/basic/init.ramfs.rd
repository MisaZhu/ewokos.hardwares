# MTT E300 boot RAMFS profile (self-root bring-up stage).
# /sbin/init runs this before selecting the persistent rootfs; with
# rootfs=self and no /etc/init.rd the init rescue_shell then starts
# /drivers/e300/uartd, sessiond and the serial login session.
@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/ramfsd /tmp
@/bin/ipcserv /drivers/logd -k /dev/log
@/bin/ipcserv /drivers/e300/net /dev/eth0
@/bin/ipcserv /drivers/netd /dev/net0 /dev/eth0
@/bin/ipcserv /drivers/fand /dev/fan
@/bin/ipcserv /drivers/e300/usbhostd /dev/usb0
@/bin/ipcserv /drivers/e300/hid_keybd /dev/keyb0 /dev/usb0
@/bin/ipcserv /drivers/e300/hid_moused /dev/mouse0 /dev/usb0
