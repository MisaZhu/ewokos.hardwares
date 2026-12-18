# 日志通道: 不起 logd 就没有 /dev/log, 所有驱动的 slog() 会被 sout() 静默丢弃
# (打开失败即丢)。起 logd 后 `cat /dev/log` 即可看到 usbhostd/hid_*/... 的
# 诊断; 环形缓冲满了丢最旧的, 写者不阻塞, 读空即 EOF。
@/bin/ipcserv /drivers/logd /dev/log

#@/bin/ipcserv /drivers/strix.halo/ttyd /dev/tty0
@/bin/ipcserv /sbin/sessiond
#@/bin/bgrun /bin/session -r -t /dev/tty0

@/bin/ipcserv /drivers/displaymand        
@/bin/ipcserv /drivers/strix.halo/fbdisplayd      /dev/disp0
@/bin/ipcserv /drivers/fontd           

@/bin/ipcserv /drivers/consoled        -i /dev/keyb0
@set_stdio /dev/console0

@/bin/ipcserv /drivers/timerd          
@/bin/ipcserv /drivers/piped           /dev/pipe0
@/bin/ipcserv /drivers/ramfsd          /tmp
@/bin/ipcserv /drivers/nulld           /dev/null

#@/bin/ipcserv /drivers/strix.halo/ps2keybd    /dev/keyb0
#@/bin/ipcserv /drivers/strix.halo/ps2moused   /dev/mouse0

@/bin/ipcserv /drivers/strix.halo/usbhostd    /dev/hid0
@/bin/ipcserv /drivers/strix.halo/hid_keybd   /dev/keyb0  /dev/hid0
@/bin/ipcserv /drivers/strix.halo/hid_moused  /dev/mouse0 /dev/hid0

@/bin/bgrun /bin/session -r -t /dev/console0
