# Apple M4 persistent desktop profile.
# The boot RAMFS profile has already started timerd, ramfsd, ttyd and
# sessiond; this profile starts all persistent-root services and the UI
# after switchroot.
# The boot RAMFS /tmp mount is detached by switchroot; remount a fresh tmpfs
# on the persistent rootfs /tmp so locks/logs never leak across boots.
@/bin/ipcserv /drivers/ramfsd /tmp
@/bin/ipcserv /drivers/piped /dev/pipe0
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /drivers/logd /dev/log
@/bin/ipcserv /drivers/m4/wland /dev/wl0
@/bin/ipcserv /drivers/netd /dev/net0 /dev/wl0
# Wired BCM57762 (tg3) Ethernet on a second netd instance; Wi-Fi stays
# the primary stack on /dev/net0 so SSH and setup keep working.
@/bin/ipcserv /drivers/m4/net /dev/eth0
@/bin/ipcserv /drivers/netd /dev/net1 /dev/eth0
# Mount /dev/sound0 before exposing SSH so early sessions never race the
# vdevice mount (m4soundd has no hardware bring-up at start).
@/bin/ipcserv /drivers/m4/m4soundd /dev/sound0
# Apple AVD hardware video decoder (lazy firmware boot on first open).
@/bin/ipcserv /drivers/m4/avdd /dev/avd
@/bin/bgrun /sbin/sshd
# Display + GPU desktop stack.
@/bin/ipcserv /drivers/m4/g2dd /dev/g2d
@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/m4/displayd /dev/disp0
# VNC mirror + remote input server (xserverd auto-attaches the mirror).
@/bin/ipcserv /drivers/m4/vncd /dev/vnc
# USB host controller + HID input.
@/bin/ipcserv /drivers/m4/usbhostd /dev/usb0
@/bin/ipcserv /drivers/m4/hid_keybd /dev/keyb0 /dev/usb0
@/bin/ipcserv /drivers/m4/hid_moused /dev/mouse0 /dev/usb0
# Built-in BCM4388 PCIe Bluetooth HCI transport + HID consumers.
@/bin/ipcserv /drivers/m4/btd /dev/bt0
@/bin/ipcserv /drivers/m4/hid_moused /dev/mouse1 /dev/bt0 bt
@/bin/ipcserv /drivers/m4/hid_keybd /dev/keyb1 /dev/bt0 bt
@/bin/ipcserv /drivers/m4/powerd /dev/power0
# Desktop UI.
@/bin/ipcserv /drivers/fontd
@/bin/ipcserv /drivers/xserverd /dev/x
@/bin/bgrun /sbin/x/xmouse /dev/mouse0
@/bin/bgrun /sbin/x/xmouse /dev/mouse1
@/bin/bgrun /sbin/x/xim_none /dev/keyb0
@/bin/bgrun /sbin/x/xim_none /dev/keyb1
# Remote VNC input: /dev/vnc doubles as a mouse + keyboard device.
@/bin/bgrun /sbin/x/xmouse /dev/vnc
@/bin/bgrun /sbin/x/xim_none /dev/vnc
@/bin/bgrun /bin/x/xsession misa
# Keep the persistent init alive; sleep() uses a 32-bit microsecond argument.
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
/bin/sleep 3600
