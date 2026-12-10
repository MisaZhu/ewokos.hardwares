@/bin/ipcserv /drivers/k3/k3_uartd /dev/tty0
# GMAC 总线 stall 已修(APMU 页偏移+时钟门控+解复位),net 探测不再挂死启动;
# 但 DMA 软复位(SWR)尚不能完成、PHY 链路未起,net 当前优雅失败(无 eth0)。
# 阶段9 剩余:DMA 复位完成 + PHY bring-up。
@/bin/ipcserv /drivers/k3/net /dev/eth0

$

@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /drivers/piped /dev/pipe0
@/bin/ipcserv /drivers/ramfsd /tmp

@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0