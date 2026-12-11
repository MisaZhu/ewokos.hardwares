@/bin/ipcserv /drivers/k3/k3_uartd /dev/tty0
# PCIe 总线所有者:port0(x4 M-Key)/port3(x1) bring-up + 枚举快照 /dev/pcie0
@/bin/ipcserv /drivers/k3/pcied /dev/pcie0
# GMAC bring-up 已完成(eth0 注册,link up 1000Mb/s 全双工)
@/bin/ipcserv /drivers/k3/net /dev/eth0
# NVMe 数据盘:首个 ext3 分区挂 /mnt(llm 模型);无盘/无 ext3 时优雅失败不阻塞
@/bin/ipcserv /sbin/sdfsd -n /mnt
# 命令行 llm 测试(sim 后端 ops.cubin),模型在 NVMe /mnt/models
export A100_FORCE_SIM=1
@/bin/llm --raw /mnt/models/Llama-3.2-1B-Instruct-Q4_K_M.gguf --cubin /lib/kuda/ops.cubin --prompt "The capital of France is" --tokens 24 > /dev/tty0

$

@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /drivers/piped /dev/pipe0
@/bin/ipcserv /drivers/ramfsd /tmp

@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0