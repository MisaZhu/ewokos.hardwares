@export TZ=CST-8
@/bin/ipcserv /drivers/logd /dev/log
@/bin/ipcserv /drivers/raspi5/g2dd

@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/raspi5/fbdisplayd      /dev/disp0
@/bin/ipcserv /drivers/fontd

@/bin/ipcserv /sbin/splashd -w 320 -h 240 -f 12 -d -i  0
@/bin/splash -i /usr/system/images/logos/ewokos.png -m "start..."

@/bin/splash -m "start /dev/tty0" -p 10
@/bin/ipcserv /drivers/raspi5/uartd         /dev/tty0

# take the cooling fan over from the EEPROM bootloader as early as possible
@/bin/ipcserv /drivers/raspi5/fand          /dev/fan
@/bin/ipcserv /drivers/raspi5/cpud          /dev/cpu

#@/bin/splash -m "mount NVMe at /mnt" -p 16
#@/bin/ipcserv /drivers/raspi5/nvmefsd       /mnt

@/bin/splash -m "run sessiond" -p 12
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0

@/bin/splash -m "start /dev/timer" -p 20
@/bin/ipcserv /drivers/timerd

@/bin/ipcserv /drivers/waveshare/gt911_touchd -t 1 /dev/touch0

@/bin/splash -m "start /dev/hid0" -p 25
@/bin/ipcserv /drivers/raspi5/usbhostd    /dev/hid0

@/bin/splash -m "start /dev/keyb0" -p 28
@/bin/ipcserv /drivers/raspi5/hid_keybd   /dev/keyb0  /dev/hid0
@/bin/ipcserv /drivers/raspi5/hid_moused  /dev/mouse0 /dev/hid0
#@/bin/ipcserv /drivers/raspi5/hid_touchd  /dev/touch0 /dev/hid0

@/bin/splash -m "mount /tmp" -p 40
@/bin/ipcserv /drivers/piped           /dev/pipe0
@/bin/ipcserv /drivers/ramfsd          /tmp

@/bin/splash -m "start /dev/null" -p 50
@/bin/ipcserv /drivers/nulld           /dev/null

@/bin/splash -m "start /dev/wl0" -p 60
@/bin/ipcserv /drivers/raspi5/wland          /dev/wl0

@/bin/splash -m "start /dev/net0" -p 70
@/bin/ipcserv /drivers/netd                  /dev/net0 /dev/wl0

@/bin/splash -m "start /dev/time" -p 80
@/bin/ipcserv /drivers/timed    /dev/time

#@/bin/splash -m "start telnetd" -p 83
#@/bin/bgrun /sbin/telnetd

@/bin/splash -m "start sshd" -p 84
@/bin/bgrun /sbin/sshd

@/bin/splash -m "start /dev/bt0" -p 85
@/bin/ipcserv /drivers/raspi5/btd    /dev/bt0
@/bin/ipcserv /drivers/raspi5/hid_moused  /dev/mouse1 /dev/bt0 bt
@/bin/ipcserv /drivers/raspi5/hid_keybd  /dev/keyb1 /dev/bt0 bt
@/bin/ipcserv /drivers/raspi5/hid_joystickd  /dev/joystick0 /dev/bt0 bt

@/bin/splash -m "loading fonts" -p 90
@/bin/bgrun /bin/load_font

@/bin/splash -m "start inputs" -p 95
@/bin/bgrun /sbin/x/xtouch /dev/touch0
@/bin/bgrun /sbin/x/xmouse /dev/mouse0
@/bin/bgrun /sbin/x/xmouse /dev/mouse1
@/bin/bgrun /sbin/x/xim_none /dev/keyb0
@/bin/bgrun /sbin/x/xim_none /dev/keyb1
@/bin/bgrun /sbin/x/xim_none /dev/joystick0

@/bin/splash -m "start x" -p 100
@/bin/ipcserv /drivers/xserverd     -d 0   /dev/x
@/bin/bgrun /bin/x/xsession  misa
