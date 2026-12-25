@/bin/ipcserv /drivers/logd /dev/log

@/bin/ipcserv /drivers/raspix/uartd         /dev/tty0
@/bin/ipcserv /drivers/raspix/cpud          /dev/cpu
# Minimal power daemon: root-gated PM-watchdog shutdown/reboot on /dev/power0.
@/bin/ipcserv /drivers/raspix/powerd        /dev/power0
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0 

@/bin/ipcserv /drivers/displaymand        
#@/bin/ipcserv /drivers/raspix/fbdisplayd      /dev/disp0
@/bin/ipcserv /drivers/raspix/dsi_fbdisplayd /dev/disp0
@/bin/ipcserv /drivers/fontd           

#@/bin/ipcserv /drivers/consoled        -i /dev/keyb0
@/bin/ipcserv /drivers/consoled        
@set_stdio /dev/console0

@/bin/ipcserv /drivers/timerd          
@/bin/ipcserv /drivers/piped           /dev/pipe0
@/bin/ipcserv /drivers/ramfsd          /tmp
@/bin/ipcserv /drivers/nulld           /dev/null

#@/bin/ipcserv /drivers/raspix/btd    /dev/bt0
#@/bin/ipcserv /drivers/raspix/hid_joystickd /dev/js1 /dev/bt0 bt

@/bin/ipcserv /drivers/raspix/usbhostd    /dev/hid0
@/bin/ipcserv /drivers/raspix/hid_keybd   /dev/keyb0  /dev/hid0
@/bin/ipcserv /drivers/raspix/hid_moused  /dev/mouse0 /dev/hid0
@/bin/ipcserv /drivers/raspix/hid_touchd  /dev/touch0 /dev/hid0
@/bin/ipcserv /drivers/raspix/hid_joystickd /dev/js0  /dev/hid0

@/bin/bgrun /bin/session -r -t /dev/console0
