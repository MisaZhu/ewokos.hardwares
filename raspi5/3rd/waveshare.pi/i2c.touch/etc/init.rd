@/bin/ipcserv /drivers/logd /dev/log

#@/bin/ipcserv /drivers/raspi5/uartd         /dev/tty0

@/bin/ipcserv /drivers/displaymand        
@/bin/ipcserv /drivers/raspi5/fbdisplayd      /dev/disp0
@/bin/ipcserv /drivers/fontd           

@export UX_ID=0
@/bin/ipcserv /drivers/consoled       
@set_stdio /dev/console0

@/bin/ipcserv /drivers/timerd          

@/bin/ipcserv /drivers/waveshare/gt911_touchd -t 0 /dev/touch0

@/bin/ipcserv /drivers/piped           /dev/pipe0
@/bin/ipcserv /drivers/ramfsd          /tmp
@/bin/ipcserv /drivers/nulld           /dev/null

@/bin/ipcserv /sbin/sessiond

@/bin/load_font
@/bin/ipcserv /drivers/xserverd        /dev/x

@/bin/bgrun /sbin/x/xtouch 
@/bin/bgrun /sbin/x/xim_vkey -h 168
@/bin/bgrun /bin/x/xsession  misa 
