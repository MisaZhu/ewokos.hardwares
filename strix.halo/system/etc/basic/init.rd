# 串口控制台 (ttyd) 关闭: 目标机无串口, 起它也没有可用输入。
# 噪声洪流的根因已在驱动里修掉 (kernel/bsp/uart.c uart_getc: 悬空端口 LSR 读回
# 全 1 时判为"无串口、无数据"), 所以现在即使取消下行注释也不会再刷噪声回显;
# 真要串口台 (例如调试用 USB 转串口) 时取消下行注释。
#@/bin/ipcserv /drivers/strix.halo/ttyd /dev/tty0

# 日志通道: 不起 logd 就没有 /dev/log, 所有驱动的 slog() 会被 sout() 静默丢弃
# (打开失败即丢)。起 logd 后 `cat /dev/log` 即可看到 usbhostd/nvmefsd/... 的
# 诊断; 环形缓冲满了丢最旧的, 写者不阻塞, 读空即 EOF。
@/bin/ipcserv /drivers/logd /dev/log

@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/piped  /dev/pipe0
@/bin/ipcserv /drivers/ramfsd /tmp
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /sbin/sessiond

# USB: usbhostd/hid_* 已移到 system/gui 阶段构建, basic-only 镜像不含这些二进制;
# 需要 USB 键鼠请构建到 gui 运行级 (etc/gui/init.rd 内已有对应启动行)。
#@/bin/ipcserv /drivers/strix.halo/usbhostd    /dev/hid0
#@/bin/ipcserv /drivers/strix.halo/hid_keybd   /dev/keyb0  /dev/hid0
#@/bin/ipcserv /drivers/strix.halo/hid_moused  /dev/mouse0 /dev/hid0

# VGA 控制台: 用户态接管 (console_handoff 之后), 系统输出经 /dev/vga0 可见;
# GOP 机器 (UEFI-only, 无文本区) 上 vgacond 写 GOP 帧缓冲 —— 唯一可见输出
@/bin/ipcserv /drivers/strix.halo/vgacond /dev/vga0

# GOP 图形会话: 登录/shell 渲染到 vgacond (真机 UEFI 唯一可交互控制台)

# 存储驱动: 按硬件存在性自动挂载 (探测失败则自行退出, 不影响启动)
# 注: atafd 不在此启动 —— 根盘位于 AHCI 时 atafs 会与 sdfsd 双挂载同一
# HBA 端口导致死锁; SATA 数据盘测试用 scripts/periph_test.exp (pc+ahci0)
@/bin/bgrun /drivers/strix.halo/nvmefsd /mnt/nvme
@/bin/bgrun /drivers/strix.halo/sdhcid /mnt/sd

#@/bin/bgrun /bin/session -r -t /dev/tty0
@/bin/bgrun /bin/session -r -t /dev/vga0
