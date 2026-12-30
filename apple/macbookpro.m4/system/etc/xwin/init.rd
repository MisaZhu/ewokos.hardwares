@export TZ=CST-8
@/bin/ipcserv /drivers/logd -k /dev/log

# Display + GPU desktop stack.
@/bin/ipcserv /drivers/macbookpro.m4/g2dd /dev/g2d
@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/macbookpro.m4/displayd /dev/disp0
@/bin/ipcserv /drivers/fontd

@/bin/ipcserv /sbin/splashd -w 800 -h 480 -f 24 -d
@/bin/splash -i /usr/system/images/logos/ewokos.png -m "start..."

@/bin/splash -m "start /tmp /dev/pipe0 /dev/null" -p 2
@/bin/ipcserv /drivers/ramfsd /tmp
@/bin/ipcserv /drivers/piped /dev/pipe0
@/bin/ipcserv /drivers/nulld /dev/null

@/bin/splash -m "start sudod" -p 3
@/bin/ipcserv /sbin/sudod

@/bin/splash -m "start /dev/power0" -p 4
@/bin/ipcserv /drivers/macbookpro.m4/powerd /dev/power0

@/bin/splash -m "start /dev/wl0" -p 5
@/bin/ipcserv /drivers/macbookpro.m4/wland /dev/wl0

@/bin/splash -m "start /dev/net0" -p 6
@/bin/ipcserv /drivers/netd /dev/net0 /dev/wl0

@/bin/splash -m "start /dev/time" -p 7
@/bin/ipcserv /drivers/timed /dev/time

@/bin/splash -m "start /dev/sound0 /dev/avd" -p 8
@/bin/ipcserv /drivers/macbookpro.m4/m4soundd /dev/sound0
@/bin/ipcserv /drivers/macbookpro.m4/avdd /dev/avd
@/bin/splash -m "start sshd" -p 9
@/bin/bgrun /sbin/sshd


# VNC mirror + remote input server (xserverd auto-attaches the mirror).
@/bin/splash -m "start /dev/vnc" -p 10
@/bin/ipcserv /drivers/macbookpro.m4/vncd /dev/vnc

@/bin/splash -m "start /dev/usb0" -p 20
@/bin/ipcserv /drivers/macbookpro.m4/usbhostd /dev/usb0
@/bin/splash -m "start /dev/keyb0 /dev/mouse0" -p 25
@/bin/ipcserv /drivers/macbookpro.m4/hid_keybd /dev/keyb0 /dev/usb0
@/bin/ipcserv /drivers/macbookpro.m4/hid_moused /dev/mouse0 /dev/usb0

# Built-in Apple keyboard / Force Touch trackpad over DockChannel MTP.
@/bin/splash -m "start /dev/mtphid0" -p 30
@/bin/ipcserv /drivers/macbookpro.m4/mtphid /dev/mtphid0
@/bin/splash -m "start /dev/keyb2 /dev/touchpad0" -p 35
@/bin/ipcserv /drivers/macbookpro.m4/hid_keybd /dev/keyb2 /dev/mtphid0
@/bin/ipcserv /drivers/macbookpro.m4/hid_moused /dev/mouse2 /dev/mtphid0
@/bin/ipcserv /drivers/macbookpro.m4/hid_touchpadd /dev/touchpad0 /dev/mtphid0

# Keyboard backlight (fpwm1 channel 0).
@/bin/splash -m "start /dev/kbdlight0" -p 40
@/bin/ipcserv /drivers/macbookpro.m4/kbdlightd /dev/kbdlight0

# Built-in BCM4388 PCIe Bluetooth HCI transport + HID consumers.
@/bin/splash -m "start /dev/bt0" -p 45
@/bin/ipcserv /drivers/macbookpro.m4/btd /dev/bt0
@/bin/ipcserv /drivers/macbookpro.m4/hid_moused /dev/mouse1 /dev/bt0 bt
@/bin/ipcserv /drivers/macbookpro.m4/hid_keybd /dev/keyb1 /dev/bt0 bt

# Desktop UI.

@/bin/splash -m "start x" -p 60
@/bin/ipcserv /drivers/xserverd /dev/x
@/bin/splash -m "start x input" -p 80
@/bin/bgrun /sbin/x/xmouse /dev/mouse0
@/bin/bgrun /sbin/x/xmouse /dev/mouse1
@/bin/bgrun /sbin/x/xmouse /dev/mouse2
@/bin/bgrun /sbin/x/xim_none /dev/keyb0
@/bin/bgrun /sbin/x/xim_none /dev/keyb1
@/bin/bgrun /sbin/x/xim_none /dev/keyb2
@/bin/bgrun /sbin/x/xtouch -m /dev/touchpad0

# Remote VNC input: /dev/vnc doubles as a mouse + keyboard device.
@/bin/bgrun /sbin/x/xmouse /dev/vnc
@/bin/bgrun /sbin/x/xim_none /dev/vnc

# -p 100 makes splashd exit so the desktop session owns the screen.
@/bin/splash -m "start xsession" -p 100
@/bin/bgrun /bin/x/xsession misa

