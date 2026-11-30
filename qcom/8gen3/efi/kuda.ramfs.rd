@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/ramfsd            /tmp
@/bin/ipcserv /drivers/8gen3/uartd        /dev/tty0
@set_stdio /dev/tty0
@export ADRENO_ENABLE=1
@/bin/ipcserv /drivers/8gen3/g2dd        /dev/g2d
@/bin/ipcserv /drivers/8gen3/net         /dev/eth0
@/bin/ipcserv /drivers/netd              /dev/net0 /dev/eth0
@/bin/sleep 5
@/bin/devcmd /dev/net0 ip
@/bin/ipcserv /drivers/nfsfsd /mnt/nfs 192.168.8.1:/Users/tony/work/nfs-orin
#@/bin/kuda_vec_add
@cd /tmp
@/bin/llm --gen /mnt/nfs/llama.gguf --cubin /lib/kuda/ops.q8b --prompt "Count from 1 to 10 separated by commas." --tokens 16 --temp 0 --ctx 2048
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0
