# Apple M4 persistent desktop profile.
# The boot RAMFS profile has already started timerd, ramfsd, ttyd and
# sessiond; this profile starts all persistent-root services and the UI
# after switchroot.
@export TZ=CST-8

@/bin/ipcserv /drivers/piped /dev/pipe0
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /drivers/logd /dev/log
# Start powerd FIRST: it pings the boot chain's 60s WD1 guard from here on.
# Any slow bring-up after this (displayd DCP/HPD up to 45s, btd, wlan) used to
# run with no one feeding WD1, so a slow monitor HPD reset the SoC back to macOS.
@/bin/splash -m "start /dev/power0" -p 10
@/bin/ipcserv /drivers/macmini.m4/powerd /dev/power0
# Raise the P-cluster from the firmware default P-state (~2.1GHz) to the
# max requested state; the DVFS hardware clamps to what thermals/power
# allow.  Without this the whole desktop runs at half the core frequency.
@/bin/dvfsprobe set 18
@/bin/ipcserv /drivers/macmini.m4/wland /dev/wl0
@/bin/ipcserv /drivers/netd /dev/net0 /dev/wl0

# Mount /dev/sound0 before exposing SSH so early sessions and test scripts
# never race the vdevice mount (m4soundd has no hardware bring-up at start).
@/bin/ipcserv /drivers/macmini.m4/m4soundd /dev/sound0
# Apple AVD hardware video decoder (lazy firmware boot on first open).
@/bin/ipcserv /drivers/macmini.m4/avdd /dev/avd
@/bin/bgrun /sbin/sudod
@/bin/bgrun /sbin/sshd

# Display + GPU desktop stack.
@/bin/ipcserv /drivers/macmini.m4/g2dd /dev/g2d
@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/macmini.m4/displayd /dev/disp0
# VNC mirror + remote input server (xserverd auto-attaches the mirror).
@/bin/ipcserv /drivers/fontd

@/bin/ipcserv /sbin/splashd -w 320 -h 240 -f 12 -d
@/bin/splash -i /usr/system/images/logos/ewokos.png -m "start..."

# USB host controller + HID input.
@/bin/splash -m "start /dev/usb0" -p 30
@/bin/ipcserv /drivers/macmini.m4/usbhostd /dev/usb0
@/bin/ipcserv /drivers/macmini.m4/hid_keybd /dev/keyb0 /dev/usb0
@/bin/ipcserv /drivers/macmini.m4/hid_moused /dev/mouse0 /dev/usb0

@/bin/splash -m "start /dev/time" -p 35
@/bin/ipcserv /drivers/timed

# Built-in BCM4388 PCIe Bluetooth HCI transport + HID consumers.
@/bin/splash -m "start /dev/bt0" -p 55
@/bin/ipcserv /drivers/macmini.m4/btd /dev/bt0
@/bin/ipcserv /drivers/macmini.m4/hid_moused /dev/mouse1 /dev/bt0 bt
@/bin/ipcserv /drivers/macmini.m4/hid_keybd /dev/keyb1 /dev/bt0 bt

@/bin/splash -m "start /dev/vnc" -p 65
@/bin/ipcserv /drivers/macmini.m4/vncd /dev/vnc

# Desktop UI.
@/bin/splash -m "start /dev/x" -p 85
@/bin/ipcserv /drivers/xserverd /dev/x
@/bin/bgrun /sbin/x/xmouse /dev/mouse0
@/bin/bgrun /sbin/x/xmouse /dev/mouse1
@/bin/bgrun /sbin/x/xim_none /dev/keyb0
@/bin/bgrun /sbin/x/xim_none /dev/keyb1

# Remote VNC input: /dev/vnc doubles as a mouse + keyboard device.
@/bin/bgrun /sbin/x/xmouse /dev/vnc
@/bin/bgrun /sbin/x/xim_none /dev/vnc

@/bin/splash -m "startx" -p 100
@/bin/bgrun /bin/x/xsession misa

#@/bin/bgrun /bin/m4bootarm
