@export TZ=CST-8
@/bin/ipcserv /drivers/logd /dev/log

#@/bin/ipcserv /drivers/raspix/g2dd

@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/raspix/fbdisplayd      /dev/disp0
#@/bin/ipcserv /drivers/raspix/dsi_fbdisplayd /dev/disp0
@/bin/ipcserv /drivers/fontd

@/bin/ipcserv /sbin/splashd -w 320 -h 240 -f 12 -d
@/bin/splash -i /usr/system/images/logos/ewokos.png -m "start..."

@/bin/splash -m "start /dev/tty0" -p 10
@/bin/ipcserv /drivers/raspix/uartd         /dev/tty0
@/bin/ipcserv /drivers/raspix/cpud          /dev/cpu
# Minimal power daemon: root-gated PM-watchdog shutdown/reboot on /dev/power0.
@/bin/ipcserv /drivers/raspix/powerd        /dev/power0

# USB HID input (QEMU raspi3b/raspi2b dwc2 and real-hw DWC OTG): usbhostd
# owns the controller and publishes /dev/hid0; hid_keybd/hid_moused turn
# HID reports into /dev/keyb0 and /dev/mouse0 for the X input bridges below.
@/bin/splash -m "start usb hid" -p 11
@/bin/ipcserv /drivers/raspix/usbhostd    /dev/hid0
@/bin/ipcserv /drivers/raspix/hid_keybd   /dev/keyb0  /dev/hid0
@/bin/ipcserv /drivers/raspix/hid_moused  /dev/mouse0 /dev/hid0

@/bin/splash -m "run sessiond" -p 12
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0 

@/bin/splash -m "start /dev/timer" -p 20
@/bin/ipcserv /drivers/timerd


@/bin/splash -m "mount /tmp" -p 40
@/bin/ipcserv /drivers/piped           /dev/pipe0
@/bin/ipcserv /drivers/ramfsd          /tmp

@/bin/splash -m "start /dev/null" -p 50
@/bin/ipcserv /drivers/nulld           /dev/null

#@/bin/splash -m "start /dev/sound0" -p 55
#@/bin/ipcserv /drivers/raspix/soundd           /dev/sound0
# HDMI audio (Pi4/Pi3/PiZero2): use instead of the analog soundd above.
#@/bin/ipcserv /drivers/raspix/hdmi_soundd      /dev/sound0

#@/bin/splash -m "start /dev/wl0" -p 60
#@/bin/ipcserv /drivers/raspix/wland          /dev/wl0

# USB CDC-ECM networking (QEMU usb-net on the dwc2 root port): usbnetd
# bridges the function claimed by usbhostd to /dev/eth0 for netd.
@/bin/splash -m "start /dev/eth0" -p 60
@/bin/ipcserv /drivers/usbnetd               /dev/eth0 /dev/hid0

@/bin/splash -m "start /dev/net0" -p 70
@/bin/ipcserv /drivers/netd                  /dev/net0 /dev/eth0

@/bin/splash -m "start /dev/time" -p 80
@/bin/ipcserv /drivers/timed    /dev/time

#@/bin/splash -m "start telnetd" -p 83
#@/bin/bgrun /sbin/telnetd

@/bin/splash -m "start sshd" -p 84
@/bin/bgrun /sbin/sshd

#@/bin/splash -m "start /dev/bt0" -p 85
#@/bin/ipcserv /drivers/raspix/btd    /dev/bt0
#@/bin/ipcserv /drivers/raspix/hid_joystickd /dev/js1 /dev/bt0 bt

#@/bin/splash -m "load fonts" -p 90
#@/bin/load_font

#@/bin/splash -m "start xtouch" -p 95
#@/bin/bgrun /sbin/x/xtouch

#@/bin/splash -m "start xim" -p 98
#@/bin/bgrun /sbin/x/xim_vkey -h 168

@/bin/splash -m "start x" -p 100
@/bin/ipcserv /drivers/xserverd        /dev/x

@/bin/bgrun /sbin/x/xmouse /dev/mouse0
@/bin/bgrun /sbin/x/xim_none /dev/keyb0

@/bin/bgrun /bin/x/xsession  misa
