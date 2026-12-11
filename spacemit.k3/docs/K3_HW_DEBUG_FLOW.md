# K3 真机调试流程（bb MCP 复位/日志 + fastboot 灌入）

2026-12-09 在 `k3_com260_ifx`（SN `COM3K3161280320`）上用 Linux 6.18.3 blob 实测通过。
本文件只记录**已验证**的链路与实测踩到的坑；EwokOS 真机灌入的待定项见第 5 节。

## 1. 环境

| 项 | 值 |
|---|---|
| 板子 | `k3_com260_ifx`，U-Boot 2022.10（Build `jenkins-BSP-build-bsp-deb-513`） |
| 调试链路 | Pico UART+GPIO Bridge（`cafe:4004`）→ `/dev/cu.usbmodem14101`，115200 8N1 |
| Pico 引脚 | GP10=软 UART TX（→ 板 RX）、GP11=软 UART RX（← 板 TX）、GP13=reset（低有效 100ms）、TX 字符间延迟 20000µs |
| bb MCP 服务 | `~/work/bb`，常驻 `127.0.0.1:8899`（MCP over TCP，行分隔 JSON-RPC）+ Web `8800` |
| 主机 fastboot | `/opt/homebrew/bin/fastboot`，设备 `COM3K3161280320` |
| Type-C | `dwc3@cad00000` peripheral（gadget 0）；Type-A 是 host 口，不能互换 |

### bb MCP 的调用方式

该服务**没有注册到当前 Qoder 会话**（`mcp_list` 里没有 `board-pxe`），直接走它的 TCP 传输即可：

```bash
cat > /tmp/mcpq.py <<'EOF'
import json, socket, sys
def call(method, params=None, timeout=120):
    s = socket.create_connection(("127.0.0.1", 8899), timeout=timeout)
    req = {"jsonrpc": "2.0", "id": 1, "method": method}
    if params is not None:
        req["params"] = params
    s.sendall((json.dumps(req) + "\n").encode())
    buf = b""
    s.settimeout(timeout)
    while not buf.endswith(b"\n"):
        c = s.recv(65536)
        if not c:
            break
        buf += c
    s.close()
    return json.loads(buf.decode())
m = sys.argv[1]
p = json.loads(sys.argv[2]) if len(sys.argv) > 2 else None
print(json.dumps(call(m, p), ensure_ascii=False, indent=1))
EOF

python3 /tmp/mcpq.py tools/list
python3 /tmp/mcpq.py tools/call '{"name":"hw_status","arguments":{}}'
```

本流程用到的工具：`hw_reset`、`hw_status`、`hw_gpio`、`serial_log`、`serial_send`、`serial_control`。

## 2. 板子当前 U-Boot env（2026-12-09 23:33 实测）

```
bootdelay=5
bootcmd=i2c dev 6; i2c mw 0x4c 0x4c 0x17; fastboot usb 0
bootcmd_prev=run net_boot
typec_knl=140000000
typec_ramdisk=141000000
typec_fdt=144000000
typec_ramdisk_size=261bb5c
typec_boot=run typec_boot_prep; run typec_check
typec_enter=fastboot usb 0; run typec_boot
```

- `i2c dev 6; i2c mw 0x4c 0x4c 0x17` 是 Type-C gadget 能枚举的前提，手动进 fastboot 时必须自己先执行。
- `typec_check` 用 `itest.l *${typec_fdt} == 0xedfe0dd0` 做 FDT 魔数门禁：主机没 stage 就什么都不做，停在提示符。
- `typec_ramdisk_size` 是硬编码十六进制长度，换 initrd 必须同步改。

## 3. 已验证流程（Linux blob）

```bash
# 1) MCP 复位（GPIO 脉冲）
python3 /tmp/mcpq.py tools/call '{"name":"hw_reset","arguments":{"via":"gpio"}}'

# 2) 5 秒 autoboot 窗口内连发 "s" 打断，落到 U-Boot 提示符
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"write","text":"s","eol":"none"}}'   # 循环 12 次，间隔 0.2s

# 3) 提示符下手动进 fastboot（注意：必须手动，理由见 4.1）
python3 /tmp/mcpq.py tools/call '{"name":"serial_send","arguments":{"command":"i2c dev 6; i2c mw 0x4c 0x4c 0x17; run typec_enter","eol":"crlf","wait":6}}'
fastboot devices                       # 期望 COM3K3161280320  fastboot

# 4) 主机 stage blob 到 0x140000000
fastboot stage /tmp/k3out/typec_blob.bin

# 5) 发 Ctrl-C 释放 fastboot 循环 → 自动 run typec_boot → booti
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"write","text":"\u0003\u0003\u0003\u0003\u0003","eol":"none"}}'

# 6) 核对日志
python3 /tmp/mcpq.py tools/call '{"name":"serial_log","arguments":{"action":"read","pattern":"Starting download|downloading|Starting kernel|Linux version|login:"}}'
```

### 实测记录（2026-12-09 23:32）

| 步骤 | 结果 |
|---|---|
| `hw_reset via=gpio` | `GPIO idx4 GP13[reset] 复位脉冲已发出(低有效,100ms)`，U-Boot SPL/U-Boot 重新起来 |
| "s" 打断 autoboot | `Autoboot in 5 seconds` → `=> [1.942] sssss`，`fastboot devices` 变空 |
| 手动 `run typec_enter` | gadget 枚举，`fastboot devices` = `COM3K3161280320 fastboot` |
| `fastboot stage` | `Sending '/tmp/k3out/typec_blob.bin' (65683 KB) OKAY [1.709s]` |
| Ctrl-C 释放 | `Starting download of 67259589 bytes` → `downloading/uploading of 67259589 bytes finished` |
| U-Boot 交接 | `Uncompressing Kernel Image` / `Moving Image from 0x140000000 to 0x102200000` / `fdt blob at 0x144000000` / `Loading Ramdisk to 3f975f000, end 3fbd7ab5c ... OK` / `Starting kernel ...` |
| Linux | `Linux version 6.18.3-generic` → `Bianbu 4.0.7` → `bianbu-spacemitk3com260ifx login:`（释放后约 18s） |

blob 校验（与 `~/work/k3/docs/TYPE-C_BOOT.md` 一致）：总长 67,259,589（`0x4024cc5`），
kernel@`0x0`→`0x140000000`（gzip `1f8b0800`）、initrd@`0x1000000`→`0x141000000`（lz4 `02214c18`）、dtb@`0x4000000`→`0x144000000`（`d00dfeed`）。

## 4. 坑（都是本次实测踩到的）

1. **bootcmd 里的 fastboot 打不断。** `common/autoboot.c:495` 在 `autoboot_keyed()` 且未开 `CONFIG_AUTOBOOT_KEYED_CTRLC` 时会 `disable_ctrlc(1)`，所以 `bootcmd` 跑起来的 `fastboot usb 0` 里 `ctrlc()` 恒为 0，Ctrl-C 完全无效（实测发 1 字节、25 字节都没反应，串口 RX 本身是好的）。**必须先打断 autoboot 拿提示符，再手动 `run typec_enter`**，此时 ctrlc 启用，Ctrl-C 一次就断。
2. **`serial_send` 的 `wait` 单位是秒**（`src/serial/index.js:158` 是 `(args.wait ?? 2) * 1000`）。传 `wait: 4000` 会挂 4000 秒。
3. **空闲后首字节可能丢**。软 UART + 20ms/字节节流下，单字节经常到不了板子；打断 autoboot 用 12 个 "s"，释放 fastboot 用 5 个 `0x03`。
4. **`fastboot oem env get/set` 未启用**（返回 `unrecognized command`），主机侧改不了 U-Boot env；env 只能从串口提示符改。`oem read`（`oem read:mem`）可用。
5. **bb 的 PXE 引擎与 NFS 守护在反复重启失败**（`启动后 8s 内控制通道未就绪(检查 sudo 免密与守护日志)`）。与本流程无关，但用 PXE/NFS 前要先解决。
6. **fastboot 缓冲区固定 `0x140000000` / 512MB**；`fdt_addr_r=0x138000000`、`ramdisk_addr_r=0x130000000` 都在它下方，Type-C 启动必须用自己的 `typec_*` 地址。

## 5. EwokOS 真机调试待定项

EwokOS 侧不能照抄上面的 `booti` 路径，需要先定这几件事：

- **内核装载方式**：`booti` 只吃 Linux Image（`Bad Linux RISCV Image magic!`），EwokOS 内核是裸 ELF。候选是 `bootelf` / `go <addr>` / `objcopy` 成裸 bin。
- **a0/a1 契约**：`kernel/bsp/start.c` 的 `_boot_start(hartid, fdt_paddr)` 依赖上游 `arch/rv64/boot.S` 保留的 a0/a1（`core_entry.S` 也用 a0 算 hart 栈）。选 `go`/`bootelf` 时要确认 U-Boot 是否仍把 hartid/FDT 放在 a0/a1，否则内核拿不到 FDT。
- **initrd 发现**：`kernel/bsp/fdt.c:366` 读 `/chosen` 的 `linux,initrd-start` / `linux,initrd-end`。要么给一份 `/chosen` 指向 stage 后地址的 dtb（QEMU 侧是 `rootfs.ext3@0x130000000` + `k3-qemu.dtb@0x138000000`），要么用 U-Boot `fdt set` 现场改。
- **blob 布局**：沿用 `kernel@0x0` / `initrd@0x1000000` / `dtb@0x4000000` 最省事，但 EwokOS 需要自己的门禁与启动命令；建议**新增** `ewok_*` env，不要覆盖现有 `typec_*`，以免影响 Linux 回退路径（`bootcmd_prev=run net_boot`）。
- **循环调试**：复位 + 打断 + stage + 释放可以脚本化；`serial_log` 的 `since`/`pattern` 用来判定卡在哪一段。

## 6. 速查

```bash
# 状态
python3 /tmp/mcpq.py tools/call '{"name":"hw_status","arguments":{}}'
python3 /tmp/mcpq.py tools/call '{"name":"serial_log","arguments":{"action":"status"}}'
fastboot devices

# 复位 → 打断 → 进 fastboot
python3 /tmp/mcpq.py tools/call '{"name":"hw_reset","arguments":{"via":"gpio"}}'
# (连发 12 次 "s"，间隔 0.2s)
python3 /tmp/mcpq.py tools/call '{"name":"serial_send","arguments":{"command":"i2c dev 6; i2c mw 0x4c 0x4c 0x17; run typec_enter","eol":"crlf","wait":6}}'

# 灌入 + 释放
fastboot stage <blob>
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"write","text":"\u0003\u0003\u0003\u0003\u0003","eol":"none"}}'

# 看日志 / 清日志
python3 /tmp/mcpq.py tools/call '{"name":"serial_log","arguments":{"action":"read","lines":60}}'
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"clear"}}'
```

板子卡死时的兜底：`hw_reset via=gpio`；`hw_reset via=power` 需要先给 Pico 配电源脚（当前 `电源: 脚 未分配`）。

## 7. EwokOS 真机启动（2026-12-09 实测到 AIA 阶段）

### 7.1 内核要包 RISC-V Image 头

这版 U-Boot 的 `booti_setup()` 只校验 `magic2 = 0x05435352`（`RSC\x05`，偏移 56）和非零 `image_size`，
然后 `relocated_addr = gd->ram_base + text_offset`（`ram_base = 0x102000000`），跳到 `relocated_addr`（头本身）。
板级实现（不动公共层）：

- `kernel/bsp/k3_image_header.S`：`j __entry` + `text_offset = 0x2000000` + `__image_size` + magic/magic2，链接到 `0x104000000`
- `kernel/mkos.lds.S`：`.init` 首位 `KEEP(*(.image_header))`（body 随之 +64），并定义 `__image_size = _bss_start - base_address`
- `kernel/mkos.lds.qemu.S`：`/DISCARD/ : { *(.image_header) }`，QEMU 镜像保持原样
- `kernel/Makefile`：`ARCH_OBJS` 加 `bsp/k3_image_header.o`

`go` 不能用：它按 `addr(argc, argv)` 调，a0/a1 不是 hartid/FDT。

### 7.2 blob 布局与启动命令

| 段 | blob 偏移 | 板子地址 | 说明 |
|---|---|---|---|
| `kernel7.img` | `0x0` | `0x140000000` | U-Boot 搬到 `0x104000000` |
| `system/build_riscv/k3/rootfs.ext3` | `0x1000000` | `0x141000000` | 64 MiB，`addr:size` 传 `141000000:4000000` |
| `k3_com260_ifx.dtb` | `0x5000000` | `0x145000000` | 必须放在 initrd 之后 |

从 U-Boot 提示符（先打断 autoboot）：

```
i2c dev 6; i2c mw 0x4c 0x4c 0x17; fastboot usb 0     # 主机 fastboot stage blob，再发 Ctrl-C
booti 140000000 141000000:4000000 145000000
```

U-Boot 会把 ramdisk 搬到高地址（实测 `3f7d7b000`）、FDT 搬到 `3f7d53000`，并把 initrd 起止写进 `/chosen`
（EwokOS 的 `kernel/bsp/fdt.c` 读 `linux,initrd-start/end`）。实测输出：

```
Moving Image from 0x140000000 to 0x104000000, end=1040bf000
[K3] early entry / [K3] fdt copied / [K3] mmu on
[K3] model=SpacemiT K3 Com260 IFX hart=0 fdt=0x3f7d53000
[K3] ram base=0x102000000 size=0x3fe000000 timebase=24000000 uart=0xd4017000
[K3] initrd=0x3f7d7b000..0x3fbd7b000 cores=8
[K3] rootfs source=initrd
```

### 7.3 本轮定位并修掉的三个问题

1. **FDT 放不下**：`K3_FDT_MAX_SIZE` 是 128 KiB，而 U-Boot 传进来的 FDT 是 162,500 字节（`0x27cc4`），
   `copy_fdt()` 直接放弃 → `fdt missing` → 回退 QEMU 默认值。已放宽到 256 KiB。
2. **`cores=64`**：`fdt_count_cpus()` 用 `strncmp(path, "/cpus/cpu@", 10)`，把 `/cpus/cpu@N/...` 的子节点也计入
   （真实 16 个 cpu 节点），内核按 64 逐个启动 hart，越界写 `startup_page[K3_HART_MAX=8]` 后挂死。
   已改为只认 `/cpus/cpu@N` 本身，并把 `enabled_harts` 夹到 `K3_HART_MAX`。
3. **IMSIC selector 步进**：`eie<i>` 的 SISELECT 是 `0xC0 + 2*i`（Linux 用 `BITS_PER_LONG / IMSIC_EIPx_BITS`），
   原来按 `0xC0 + i` 选到无效 selector，访问 SIREG 直接非法指令（实测 TVAL=`0x15151073`）。已改步进 2。

### 7.4 注意：panic 之后复位脚可能失效

EwokOS 在异常里停住之后，`hw_reset via=gpio`（100ms / 200ms / 800ms 脉冲都试过）不再让板子重启，
串口无任何输出、Type-C 也不枚举——**需要给板子断电重启**。所以真机调试时，异常路径要尽快能看到串口输出，
不要把板子停在"无输出"的死循环里。

## 8. 2026-12-10 追加结论（主机侧已验证，真机待断电重启）

### 8.1 panic 之后板子为什么救不回来

共享的 `panic()`（`kernel/platform/riscv/arch/common/src/irq.c`）结尾是
`sbi_srst_reset(SBI_SRST_RESET_TYPE_SHUTDOWN, ...)`——异常时直接把 SoC 关断，
所以 `hw_reset via=gpio` 无效、串口无输出、Type-C 不枚举。
现在 arch 层加了 `__attribute__((weak)) unsigned long arch_panic_reset_type(void)`（默认仍是 SHUTDOWN，
其它板/QEMU 行为不变），K3 在 `kernel/bsp/core.c` 覆盖为 `SBI_SRST_RESET_TYPE_COLD_REBOOT`。
之后任何 panic 都会冷重启回 U-Boot，不再需要手工断电。

### 8.2 FDT 缓冲必须留在 `.init`

`k3_fdt_copy`（256 KiB）不能挪到 `.bss`：内核在 `_boot_start` 之后还会再清一次 BSS，
实测挪过去后日志是 `[K3] fdt copied` 但 `k3_fdt_parse()` 失败 → `model=qemu-fallback`、initrd=0。
另外链接脚本把 `start*.o` 的 `.bss` 也并进 `.init`，所以"去掉 section 属性"并不生效。
代价是加载镜像从 647,624 涨到 778,696 字节。

### 8.3 AIA 细节（对照 Linux `drivers/irqchip/irq-riscv-aplic-main.c` 与 `riscv-aplic.h`）

| 项 | 值 | EwokOS 状态 |
|---|---|---|
| `DOMAINCFG` | `0x0000`，`IE=BIT(8)`，**`DM=BIT(2)`** | 已补 `DM`（真机 APLIC 有 `msi-parent`，不置 DM 不投递到 IMSIC） |
| `SOURCECFG_BASE` | `0x0004`（`base + (i-1)*4`） | 一致 |
| `TARGET_BASE` | `0x3004`，hart idx `<<18` mask `0x3fff` | 一致 |
| `SETIENUM` / `CLRIENUM` | `0x1edc` / `0x1fdc` | 一致；初始化时用 `CLRIE_BASE 0x1f00` 清掉固件遗留使能 |
| IMSIC `eie<i>` selector | `0xC0 + 2*i` | 已改步进 2（原来步进 1 → 无效 selector → SIREG 非法指令） |

真机 dtb 佐证：UART0 `interrupts = <0x2a 0x04>`（42，level-high）、APLIC `num-sources=0x200`、
IMSIC `num-ids=0x1ff`、`hart-index-bits=4`（16 hart）、`riscv,isa-extensions` 含 `sstc`
（所以定时器直接写 STIMECMP `0x14d` 合法）。

### 8.4 QEMU 冒烟

`tools/verify_qemu.sh` 在 FDT 缓冲 256 KiB 版本上出现过一次内核取指缺页（`_kernel, prefetch abort in KERNEL mode`），
同一镜像随后连跑 3 次全部通过（`model=Spacemit K3 QEMU`、`AIA ready aplic=0xe0804000 imsic=0xe0400000`、
`timer delta`、`uart rx=0x41/0x49`），判定为偶发而非本轮改动引入。

## 9. 2026-12-10 真机 bringup 现状（按移植指南阶段）

启动命令（从 U-Boot 提示符，先打断 autoboot）：

```
i2c dev 6; i2c mw 0x4c 0x4c 0x17; fastboot usb 0     # 主机 fastboot stage /tmp/k3out/ewok_blob.bin，再发 Ctrl-C
booti 140000000 141000000:4000000 145000000
```

实测串口（`/tmp/k3boot-*.log`）：

```
[K3] early entry / fdt copied / mmu on
[K3] model=SpacemiT K3 Com260 IFX hart=0 fdt=0x3f7d53000
[K3] ram base=0x102000000 size=0x3fe000000 timebase=24000000 uart=0xd4017000
[K3] initrd=0x3f7d7b000..0x3fbd7b000 cores=8
[K3] rootfs source=initrd
[K3] timer now=348325938 hz=24000000 delta=23437
kernel: start cores ... 0 1 2 3 4 5 6 7
[K3] secondary core 1..7 ready
[K3] IPI core 0..6 received
[K3-QEMU] user init online machine=spacemit-k3 cores=8 page=4096
[K3-QEMU] GMAC metadata base=0xcac82000 phy=1 irq=133 mac=18:66:96:a2:65:1d
[K3-QEMU] user heap ok / SMP thread stress ok threads=4 / SMP TLS ok threads=4
[K3-QEMU] timer delta=1100701 usec
```

| 阶段 | 状态 | 证据 |
|---|---|---|
| 1 RISC-V Image 包装 | ✅ | `Moving Image from 0x140000000 to 0x104000000`，`booti` 接受 |
| 2 最早入口与 FDT | ✅ | `fdt copied`，model/ram/initrd 全部来自真实 dtb |
| 3 链接地址/MMU/异常 | ✅ | `mmu on`、内核跑完初始化；异常路径能打印寄存器并冷重启 |
| 4 AIA 中断 | ❌ **阻塞** | 见 9.1；当前 `irq_init_arch()` 直接跳过 AIA |
| 5 定时器与串口 | ✅（串口仅轮询） | `timer now=... delta=...`、`timer delta=1100701 usec`；UART 中断依赖 AIA，未开 |
| 6 SD 与 ext3 rootfs | ✅（走 initrd） | `rootfs source=initrd`；SD 卡探测 `cmd=8 error=0x1`（疑无卡），待查 |
| 7 网络 | 🟡 平台数据就绪 | `GMAC metadata base=0xcac82000 phy=1 irq=133 mac=18:66:96:a2:65:1d`，驱动未跑 |
| 8 SMP | ✅ | 8 核就绪 + 全核 IPI + 用户态线程/TLS 压测 |
| 9 USB/显示/AI | 未开始 | — |

### 9.1 AIA 初始化挂死（唯一阻塞项）

现象：只要 `irq_init_arch()` 调用 `k3_aia_init()`，紧随其后的**第一次串口输出**就会停在半行
（例：`[K3] irq: aia_init` 无换行），之后内核不再有任何输出；板子对复位脚有响应（不是关断）。
把 `irq_init_arch()` 改成直接 return（不调用 AIA），内核就能一路启动到用户态。

已逐项排除（每次都是"只留这一项"的隔离实验）：

- APLIC `DOMAINCFG`(IE|DM) 写 —— 去掉仍挂
- APLIC `CLRIE` 清使能循环 —— 去掉仍挂
- IMSIC 间接 CSR（`SISELECT`/`SIREG`：EITHRESHOLD、EIDELIVERY、EIE 全屏蔽）—— 全部去掉仍挂
- `k3_aia_init()` 里的 `printf` —— 去掉后挂点后移到下一条输出
- `csr_clear(sie, SEIE|SSIE)` —— 去掉仍挂
- 只剩"函数体只有 base 检查 + `memset(g_enabled)`"时**依然挂**

补充事实：挂死时 UART THRE 轮询加了 6700 万次上限的冷重启保护也**不会触发**，
说明不是简单死循环，更像总线读挂死或静默 trap；此时 Pico 侧读 GP11（板子 TX）恒为 0。

代码位置：`kernel/bsp/irq.c` 的 `irq_init_arch()`（保留完整 AIA 实现但暂不调用，注释里记录了原因），
`kernel/bsp/aia.c` 的 IMSIC selector 步进 2、APLIC `DM` 位与 `CLRIE` 清使能均已按 Linux 驱动核对修正。

### 9.2 AIA 挂死的补充结论（2026-12-10 逐项隔离）

| 变体 | 结果 |
|---|---|
| `irq_init_arch()` 直接 return（不调用 AIA） | ✅ 启动到用户态 |
| 最小 `k3_aia_init()`（base 检查 + `memset`）+ 调用后**不打印** | ✅ 启动到用户态 |
| 最小 `k3_aia_init()` + 调用后**立即打印**（early 或 printf） | ❌ 停在半行 |
| 完整 `k3_aia_init()`（IMSIC 间接 CSR + APLIC MMIO + 域使能）+ 不打印 | ❌ 停在下一条内核输出 |
| 完整 `k3_aia_init()` + 内部 printf | ❌ 停在 printf 半行 |
| 完整 `k3_aia_init()` + SVC 栈 8 KiB→32 KiB | ❌ 仍挂（不是栈深度） |

即：存在两个独立触发点——"AIA 调用后立即串口输出"与"完整 AIA 操作本身"。
挂死时 UART THRE 轮询的 6700 万次冷重启保护不触发，Pico 侧读 GP11（板子 TX）恒为 0，
说明不是简单死循环。下一步建议：把 AIA 初始化挪到内核完成初始化之后（例如用户态 init 起来以后，
通过一次系统调用触发），确认是否只是早期启动阶段的状态问题。

当前代码状态：`kernel/bsp/aia.c` 保留完整且已按 Linux 驱动核对的实现；
`kernel/bsp/irq.c` 的 `irq_init_arch()` 暂时跳过 AIA（注释里写明原因），UART 中断未开。

### 9.3 用户态偶发 heap 错误

同一份镜像多次启动，有时正常打印 `[K3-QEMU] user init online` / `user heap ok`，
有时在 IPI 之后直接报：

```
error: illegel address! heap(0x400->0x3C000)
```

并打印用户态寄存器（SP=0xfff9ee10，A0/A2 里是 ASCII 串）。属于用户态 libc 堆初始化的偶发问题，
与 AIA 挂死无关，待查。

### 9.4 AIA 挂死的进一步证据（2026-12-10）

- 挂死时**没有 S 态 trap**：在 `irq_init_arch()` 里把 `stvec` 临时指向裸串口诊断入口
  （打印 scause/sepc/stval 后冷重启），没有任何输出 → 不是异常。
- 挂死时 **UART THRE 超时冷重启保护不触发**（阈值降到 200 万次）→ 也不是普通轮询死循环，
  更像 UART 侧的时钟/总线被拖死。
- **板子把 UART TX 线拉低**：Pico 侧把 GP11 改成纯输入后仍读到 0（空闲应为 1），
  重刷 GPIO 布局、重启串口监控都不能恢复。
- **APLIC 本身可访问**：只读 `DOMAINCFG` 得到 `0x80000004`（固件已置 `DM=1` 即 MSI 模式、`IE=0`），
  读操作之后串口照常输出。所以不是"外设没开时钟"，而是 AIA 的**写**操作之后 UART 被拖死。
- 关 UART 自动流控（`MCR.AFE`）无效；加大内核栈无效。

当前结论：UART/定时器/SMP/initrd/用户态可用，AIA 中断暂不可用（`irq_init_arch()` 跳过 AIA，
UART 中断未开）。后续建议从"AIA 写操作为何会拖死 UART"入手（例如逐条写 APLIC/IMSIC 并在每条之后
用裸串口打点），而不是继续在打印路径上找原因。

### 9.5 2026-12-10 收尾结论（当前代码状态）

**AIA 不是"整体不可用"，而是分层的**：

| 操作 | 结果 |
|---|---|
| `imsic_mask_all()`（屏蔽全部 EIE） | ✅ 安全 |
| `k3_aia_core_init()`（EITHRESHOLD/EIDELIVERY） | ✅ 安全 |
| APLIC `CLRIE` 清使能、`DOMAINCFG`(IE\|DM) 开域 | ✅ 安全（`AIA ready aplic=0xe0804000 imsic=0xe0400000`） |
| `k3_aia_enable(42)`（sourcecfg/target/setienum + imsic_enable + UART IER） | ❌ 之后内核不再前进（即使不打开 `sie.SEIE`） |

当前 `irq_init_arch()` 只做域级初始化（上述前四项），**不使能任何中断源**；
`arch_smp_report()` 恢复为逐核打印。

**挂死具有非确定性**：同一份镜像有时完整启动到用户态、有时停在半行；
把 AIA 完全跳过、只多打 300 行也会停在同一处 → 说明除了 AIA 之外，
串口捕获链路（Pico 软 UART）本身也存在"输出到一定量就失步"的问题。
已在板级 `uart_write`/`k3_early_puts` 里加了每字节 100µs 的发送节流（不影响功能）。

**用户态偶发 heap 错误**（约一半概率，与 AIA 无关）：
`error: illegel address! heap(0x400->0x3C000)`，出现在用户 init 刚开始、打印 `user init online` 之前。

**当前可复现的启动结果**（`/tmp/k3boot.sh`，blob 已含上述全部改动）：
内核 → `loading init ... [ok]` → 8 核就绪 + 全核 IPI → 用户 init 上线
（GMAC 平台数据、SMP 线程/TLS、timer delta 均通过）。

## 10. 2026-12-10 根因定位：UART IER 会关掉 UART 单元

之前所有"AIA 初始化导致挂死"的结论，根因其实是 **UART IER 写错了**：

- 这颗调试 UART 是 PXA 风格，IER 的高位里有 `UART_IER_UUE (0x40)` = **UART Unit Enable**。
  U-Boot 把它置上了（实测 `ier before=0x40`）。
- EwokOS 的 `k3_uart_irq_enable()` 直接 `put32(UART_IER, 0x01)`，把 UUE 冲掉 → **UART 单元被关闭**，
  发送立刻停住（实测写完 IER 后下一条 `k3_early_puts` 再也发不出来）。
- 所以只要代码路径里出现"开 UART 中断"（AIA 早期初始化、末尾初始化、探针 s4……），
  就会在随后的第一条输出处"挂死"；而不开中断的变体看起来正常——这才造成"AIA 有问题"的错觉。

修复（`kernel/bsp/uart.c`）：读-改-写，只动 8250 的低 4 位，保留 UUE/DMAE 等高位。

```c
void k3_uart_irq_enable(void) { put32(UART_IER, (get32(UART_IER) & ~0x0fU) | 0x01U); }
void k3_uart_irq_disable(void) { put32(UART_IER, get32(UART_IER) & ~0x0fU); }
```

修复后的真机状态（3/3 稳定）：

```
[K3] AIA ready aplic=0xe0804000 imsic=0xe0400000
kernel: loading init ... [ok]
[K3] secondary core 1..7 ready / IPI core 0..6 received
[K3-QEMU] user init online machine=spacemit-k3 cores=8 page=4096
[K3-QEMU] GMAC metadata base=0xcac82000 phy=1 irq=133 mac=18:66:96:a2:65:1d
[K3-QEMU] user heap ok / SMP thread stress ok / SMP TLS ok
[K3-QEMU] timer delta=1100690 usec
```

当前 AIA 路径（`irq_init_arch()` 做域级初始化；`arch_smp_report()` 在 `__irq_enable()` 之前
配 MSI 地址 → 开域 → 配源 42 并 `SETIENUM` + `sie.SEIE` → 开 UART IER）已全部接上，系统稳定。

### 10.1 剩余问题：中断尚未真正投递

给板子发字节没有出现 `[K3] uart rx=0x..`。排查到 APLIC 的 S 模式 MSI 目标地址寄存器：

```
smsicfgaddr before=0 h=0     (固件没配)
smsicfgaddr after =0 h=0     (写 0xe0400/0 之后读回仍是 0,写不进去)
```

即 `APLIC_SMSICFGADDR(0x1bc8)` / `SMSICFGADDRH(0x1bcc)` 写入无效，
MSI 因此可能发不到 IMSIC（0xe0400000）。下一步：确认这两个寄存器是否只读/需要别的时序
（例如必须在 `domaincfg.IE=0` 且特定模式下写），或 K3 这颗 APLIC 的 MSI 地址由固件以别的方式提供；
参考 Linux `drivers/irqchip/irq-riscv-aplic-main.c` 的 `aplic_init_hw_global()`。

## 11. 2026-12-10 最终状态与剩余问题

### 11.1 已确认可用的部分（3/3 稳定）

内核 → `loading init ... [ok]` → 8 核就绪 + 全核 IPI → 用户 init 上线
（GMAC 平台数据、SMP 线程/TLS、`timer delta` 均通过）。AIA 侧已验证：

- APLIC `domaincfg` 可写（IE 位生效）；`sourcecfg[42]`/`target[42]`/`setie` 写后回读正确
  （`6` / `0x2a` / bit10），即源 42 的 APLIC 配置完全正确；
- 使能后 `sie=0x222`（SSIE|STIE|SEIE），`__irq_enable()` 随后打开 `sstatus.SIE`；
- `sourcecfg[1]` 与 `SMSICFGADDR/H`(0x1bc8/0x1bcc) 写不进去（读回 0），
  其中 `domaincfg` 的 DM 位也写不掉（硬连成 MSI 模式），说明这颗 APLIC 的部分寄存器在 S 态只读。

### 11.2 剩余阻塞：EwokOS 下 UART 收不到字节

用 10 秒轮询窗口（物理地址与 `_sys_info.mmio.v_base` 虚拟设备映射两种都试过，
并且分别关掉了 IER 写、MCR 写）**都没有收到任何字节**；而复位回 U-Boot 提示符发命令
是能正常回显的。所以：

- Pico→板子的 RX 通路本身没问题；
- 是 EwokOS 侧把 UART 接收弄坏了（TX 正常）；
- 因此"外部中断没投递"只是表象——根本没有字节到达。

下一步建议：对比 U-Boot 与 EwokOS 的 UART 状态（`LCR`/`FCR`/`MCR`/`IER` 与 RX FIFO 是否被打开、
引脚复用是否被早期驱动改动），必要时在 `uart_dev_init()` 里显式打开 FIFO（`FCR`）与接收器。

## 12. 2026-12-10 最终结论：真正卡住的是 Pico 软 UART 的吞吐

把"轮询窗口"插在 AIA 各步骤之间做二分后，结论完全变了：

- 早期 AIA（`imsic_mask_all` / APLIC `CLRIE` / `csr_clear(sie)` / `printf`）之后 RX **正常**；
- 末尾 AIA（`setup_msi_addr` → `enable_domain` → `enable(42)` → UART IER）之后 RX **也正常**；
- 之前"收不到字节"的那些运行，轮询窗口都放在**内核已经打完一大堆输出之后**。

所以真正的机制是：**板子输出量一大，Pico 软 UART 的接收缓冲被灌满 → Pico 主循环卡住 →
主机→板子方向（Pico 的 TX）也一起停**。这也解释了：

- 之前"输出停在半行"的挂死（板→主机方向）；
- "EwokOS 下收不到字节"（主机→板子方向）；
- AIA 变体看起来时好时坏（只是输出量不同）；
- U-Boot 一切正常（输出少）。

验证：把轮询窗口提前（输出还少的时候），同样的 AIA 全流程下 `polled rx=0x41` 稳定出现。

**当前代码状态（已验证可启动到用户态）**

- `kernel/bsp/uart.c`：`k3_uart_irq_enable()/disable()` 改为读-改-写（保留 PXA 风格 UART 的
  `UART_IER_UUE(0x40)`，否则 UART 单元会被关掉、发送立刻停）；每字节 100µs 发送节流；
  `k3_uart_drain_rx()` 开中断前清 RX FIFO。
- `kernel/bsp/aia.c`：`k3_aia_init()`（域级：屏蔽 EIE、清 APLIC 使能、清 sie）、
  `k3_aia_setup_msi_addr()`、`k3_aia_enable_domain()`、`k3_aia_configure_source()`/`k3_aia_enable()`
  （IMSIC selector 步进 2、APLIC `DM` 位、`CLRIE` 清使能，均按 Linux 驱动核对）。
- `kernel/bsp/irq.c`：`irq_init_arch()` 做域级初始化。
- `kernel/bsp/core.c`：`arch_smp_report()` 改成汇总打印（降低输出量），并在 `__irq_enable()` 之前
  配 MSI 地址、开域、使能源 42、开 UART IER。

**剩余待办**

1. Pico 软 UART 的缓冲/主循环（`~/work/bb/pico/src/main.c` 的 `u2h` 512B 缓冲与 CDC 写阻塞）
   是真正的瓶颈：要么加大缓冲、要么换真 USB-UART，否则输出量大时板子就"失联"。
2. UART 中断投递仍需在低输出量下复测（当前 boot 后用户 init 输出较多，发字节未观察到 `uart rx`）。
3. SD 卡探测 `cmd=8 error=0x1`（疑无卡）、GMAC 驱动联调。

## 13. 2026-12-10 AIA 中断投递：MSI 到不了 IMSIC

按 Linux `drivers/irqchip/irq-riscv-aplic-msi.c` 的公式补齐了 APLIC 的 MSI 布局字段
（`lhxw=hart_index_bits=4`、`lhxs=guest_index_bits=6`、`hhxw=hhxs=0`），写入
`SMSICFGADDR=0xe0400`（IMSIC 基址>>12）、`SMSICFGADDRH=0x604000`，然后在 10 秒窗口内
轮询 IMSIC `EIP0` 的 bit42 并持续从主机发字节：

```
[K3] msiaddr set lo=00000000000e0400 hi=0000000000604000
[K3] imsic eip poll start
[K3] imsic eip poll done        ← 10 秒内 EIP[42] 从未置位
```

即 **APLIC 的 MSI 始终没有到达 IMSIC**。结合前面的事实（`SMSICFGADDR/H` 读回恒为 0、
S 态写不进去；`domaincfg` 的 DM 位也写不掉），最可能是这两个寄存器在 S 态只读、
必须由 M 态固件（OpenSBI）配置，而当前固件没有为 S 态域配置它。
OpenSBI 侧确实有 APLIC/IMSIC 驱动（`lib/utils/irqchip/aplic.c`，含
`APLIC_SMSICFGADDR(0x1bc8)/SMSICFGADDRH(0x1bcc)` 与布局字段定义），下一步应确认
`fdt_irqchip_aplic` 是否只处理 M 态域、以及 K3 是否有独立的 S 态 APLIC 域地址。

其余已确认：AIA 域级初始化、源 42 的 `sourcecfg/target/setie`（写后回读正确）、
`sie.SEIE` 均正常；UART 接收本身可用（轮询能收到 `0x41`）。

## 14. 2026-12-10 中断链路断点：UART 与 APLIC 之间

同时轮询 UART 的 `IIR`(0xd4017008) 与 APLIC 源 42 的 pending 位(`setip` 0x1c04 的 bit10)，
窗口内持续从主机发字节：

```
[K3] iir=00000000000000c1 pend=0000000000000000     ← 起始:无中断
[K3] iir=00000000000000c4 pend=0000000000000000     ← 收到字节后:IIR=0xc4
```

`IIR=0xc4` 表示 **UART 已经断言"收到数据"中断**（bit0=0 有中断、bits[3:0]=4 = RX data available），
但 **APLIC 源 42 的 pending 位始终为 0** → 断点在 **UART 中断输出 → APLIC 源 42 输入** 这一段，
而不是 MSI/IMSIC/hart 侧。

已排除/待查：
- APLIC 侧配置正确：`sourcecfg[42]` 写后回读 `6`(level-high)、`target[42]=0x2a`、`setie` bit10 置位；
- 把 sourcecfg 改成 level-low(7) 后 IIR 反而回到 `0xc1`（该轮字节可能没到，结果不具结论性）；
- 下一步应确认：K3 上 UART0 的中断线到底接到 APLIC 的哪个源（dtb 写的是 `interrupts = <0x2a 0x04>`，
  即源 42），以及是否需要额外的引脚复用/中断路由配置（对比 Linux 启动后 `/proc/interrupts` 的实际中断号）。

## 15. 2026-12-10 收尾：中断链路断点与下一步

- 扫描 APLIC 全部 512 个源的 pending 位（`setip` 0x1c00 起 16 个字），窗口内持续发字节：**一个源都没有 pending**。
  注意位索引应为 `(src-1)%32`（源从 1 开始），不是 `src%32`。
- 同时 UART 的 `IIR=0xc4`（RX data available 已挂起）→ **UART 已断言中断，但没有任何 APLIC 源看到它**。
  断点在 UART 中断输出 → APLIC 源输入这一段，与 MSI/IMSIC/hart 无关。

**下一步（已验证可行的路径）**：启动 Linux 读 `/proc/interrupts`，确认 UART0 实际挂在哪个中断号/哪个控制器上。
本次尝试用 `setenv typec_check '...init=/bin/sh...'` 注入 shell 未成功（U-Boot 没有接受这条含 `;`/`${}` 的命令，
`printenv` 仍是原值），可改用 U-Boot 交互式逐条设置、或直接在 Linux 登录提示符用已知账号登录后再查。

当前代码已是干净可用状态（诊断用的轮询/扫描已移除），blob 与 `kernel7.img` 一致。

## 16. 2026-12-10 决定性对照：Linux 用的是同一套配置

在板上启动 Linux（`init=/bin/sh`）后读 `/proc/interrupts`：

```
45: 606 0 ... APLIC-MSI-e0804000.interrupt-controller  42 Level  -fasteoi  ttyS0
```

即 Linux 用的就是**同一个 APLIC（0xe0804000）、同一个源 42、Level 触发**，且已投递 606 次中断。
EwokOS 侧的配置与之一致（`sourcecfg[42]=6` level-high、`target[42]=0x2a`、`setie` bit10、
`domaincfg IE|DM`、`sie.SEIE`，全部写后回读确认）；MSI 布局字段也核对过 dtb：
`riscv,hart-index-bits=4`、`riscv,guest-index-bits=6`、无 group → `lhxw=4, lhxs=6, hhxw=hhxs=0`，
与 Linux `irq-riscv-aplic-msi.c` 的取值一致。

**仍未解的唯一差异**：EwokOS 写 `SMSICFGADDR=0xe0400` / `SMSICFGADDRH=0x604000` 后读回仍是 0，
MSI 也始终到不了 IMSIC（`EIP[42]` 从未置位）；而 Linux 同样的写是生效的。

**下一步**（本次环境不具备，需换手段）：拿到 Linux/OpenSBI 实际生效的 `msiaddrcfg` 值。
本次 Linux shell 里 `devmem`、`busybox`、`od /dev/mem` 都不可用（`/dev/mem` 被限制），
可改用：① 用带 `CONFIG_DEVMEM` 的内核或 initramfs 里的 devmem；② 在 EwokOS 里把 APLIC 域
彻底复位（`domaincfg=0`）后再写 msiaddr 并回读；③ 直接读 OpenSBI 源码确认它是否为 S 态域
配置过 msiaddr（`lib/utils/irqchip/aplic.c` 有通用写函数，取决于 `fdt_irqchip_aplic` 是否启用）。

## 17. 2026-12-10 最后一轮：IMSIC 侧已全对，缺口在 APLIC 输入/时钟

新增回读证据：

- **IMSIC 侧完全正确**：`imsic eie=1<<42`、`deliv=1`（`EIDELIVERY` 已置位）。
- **APLIC 的 MSI 地址寄存器在 S 态完全写不进去**：即使作为整个启动里第一次 APLIC 访问去写
  （`early msiaddr lo=0 hi=0`），读回仍是 0 → 这两个寄存器大概率是 M 态专属，
  由 OpenSBI 配置（Linux 能工作正是因为固件已经配好）。
- APLIC 全部 512 个源的 pending 位始终为 0，而 UART 的 `IIR=0xc4` 表明中断已断言 → 断点在
  **UART 中断输出 → APLIC 源 42 输入**。

新的怀疑方向（下一步应查）：dtb 里 `/soc/pinctrl@d401e000` 本身也是一个中断控制器
（`interrupt-controller; interrupts = <0x3c 0x04>`，用 APLIC 源 60），并且 UART 节点带
`clocks = <core bus gate>` 与 `resets`。Linux 的 pinctrl/clock 驱动会配置引脚复用与这三路时钟，
**EwokOS 两者都没做**——UART 的 TX/RX 是 U-Boot 配好的所以能用，但"gate"时钟或引脚复用
可能正好门控了 UART 的中断输出/APLIC 输入。建议下一步在 EwokOS 里按 dtb 打开 UART 的
core/bus/gate 时钟（或至少确认 gate 的状态），再复查 APLIC pending 位。

对照基准（Linux，同板同 dtb）：`45: APLIC-MSI-e0804000.interrupt-controller 42 Level ttyS0`，606 次中断。

## 18. 2026-12-10 突破：MSI 投递链路是通的，缺口只在 UART 中断输入

用 detached 模式（`sourcecfg[42]=1`，软件可置位 pending）配合 `SETIPNUM(42)` 强制置位后：

```
[K3] forced pending: setip=0 imsic_eip0=0000040000000000
```

`imsic_eip0` 的 bit42 置位 → **APLIC → IMSIC 的 MSI 投递完全正常**
（MSI 目标地址由固件/OpenSBI 配好；EwokOS 写 `SMSICFGADDR/H` 被忽略，但硬件默认值就是对的）。

因此 AIA 基础设施（APLIC 域/源/target、IMSIC EIE/EIDELIVERY、`sie.SEIE`、MSI 投递）**全部可用**，
唯一缺口是 **UART 的中断输出没有到达 APLIC 源 42 的输入**（电平触发源的 pending 位只读、跟随输入，
软件无法强制；这也解释了之前 pending 恒为 0）。

**下一步**：按 dtb 给 UART0 打开时钟与引脚复用——UART 节点带
`clocks = <0x82 0x00 0x82 0x0a 0x81 0x19>`(core/bus/gate) 与 `resets`，
且 `/soc/pinctrl@d401e000`（本身也是中断控制器，用 APLIC 源 60）下有 `uart0-0-cfg` 等引脚组。
Linux 的 clock/pinctrl 驱动会配置这些，EwokOS 两者都没做；UART 的 TX/RX 靠 U-Boot 的配置能用，
但中断输出很可能被 gate 时钟或引脚复用门控。打开后应能直接看到 APLIC pending[42] 置位并收到中断。

当前代码已恢复干净（诊断用的 detached/强制 pending 已移除，源 42 保持 level-high）。

## 19. 2026-12-10 最终判别：UART 中断输出未接到 APLIC 源 42

- 极性排除：源 42 改成 level-low(7) 后 pending 仍为 0。
- **决定性判别**：把 UART 的 TX 中断打开（`IER = UUE|THRI`，THR 空时中断线持续断言），
  pending[42] 依然始终为 0 → **UART 的中断输出在当前 EwokOS 配置下根本没有接到 APLIC 源 42 的输入**。
- 而 detached 模式 + `SETIPNUM` 强制置位时 `imsic_eip0` 的 bit42 会置位 → APLIC→IMSIC 投递链路本身完好。

所以 AIA 侧（APLIC 域/源/target、IMSIC EIE/EIDELIVERY、MSI 投递、`sie.SEIE`）全部可用，
缺的是 **UART 中断线到 APLIC 输入这一段**：Linux 的 clock/pinctrl 驱动会配置的东西
（UART 节点 `clocks = <core bus gate>`、`resets`，以及 `/soc/pinctrl@d401e000` 下的
`uart0-0-cfg` 引脚组；该 pinctrl 本身也是中断控制器，用 APLIC 源 60）EwokOS 都没有配。
下一步：按 dtb 打开 UART0 的 core/bus/gate 时钟与引脚复用，再复查 APLIC pending[42]。

当前代码已恢复干净（诊断探针全部移除，源 42 保持 level-high），构建与启动均验证通过。

## 20. 2026-12-10 解决：UART 中断全链路打通（阶段 4/5 完成）

**根因**：8250 风格 UART 的 **`MCR.OUT2`（bit3）是中断输出的总门控**。
EwokOS 只置了 IER 的 RDI，没置 OUT2，于是 UART 内部有中断（`IIR=0xc4` 可见）
但中断线不会送到 APLIC。之前测 OUT2 时"没有效果"，是因为当时字节根本没到板子
（Pico 软 UART 吞吐/时序问题），结论是假的。

修复（`kernel/bsp/uart.c`）：

```c
void k3_uart_irq_enable(void) {
    put32(UART_IER, (get32(UART_IER) & ~0x0fU) | 0x01U);  /* 保留 PXA 的 UUE(0x40) */
    put32(UART_MCR, get32(UART_MCR) | UART_MCR_OUT2);     /* 中断输出总门控 */
}
```

实测（用户态起来后发字节）：

```
[K3] AIA ready aplic=0xe0804000 imsic=0xe0400000
[K3] smp: 7 secondary cores ready, 6 cores got IPI
[K3-QEMU] user init online machine=spacemit-k3 cores=8 page=4096
A[K3] uart rx=0x41      ← 每次发送都收到
```

链路：UART → APLIC 源 42 → MSI → IMSIC → S 态外部中断 → `handle_trap(S_EXT)` →
`arch_irq_raw()` → `k3_aia_claim()` 返回 42 → `k3_uart_irq()`。

**重要方法论**：APLIC 的 `setip` 读回在这颗 SoC 上恒为 0（detached + SETIPNUM 强制置位时
MSI 照样送达），所以**不能用 pending 位判断中断是否到达**，要看端到端的 handler 输出。

至此阶段 1–5、8 完成；阶段 6 走 initrd（SD 探测 `cmd=8 error=0x1`，疑无卡）、
阶段 7 GMAC 平台数据就绪、阶段 9 未开始。

## 21. 2026-12-10 阶段 7 尝试：标准 init 卡在 read_fs

把板级 `arch_init_program()` 从测试程序 `/sbin/boot` 换成标准 `/sbin/init`（K3 rootfs 里
`/sbin/init`、`/drivers/k3/net`、`/drivers/k3/k3_uartd` 都在），内核能正常加载并启动它：

```
kernel: loading init ... [ok]
[K3] smp: 7 secondary cores ready, 6 cores got IPI
init: read_fs failed (/sbin/core)
init: /sbin/core [failed]!
```

即标准 init 起得来，但拉起 `/sbin/core` 时 `read_fs` 失败（它要经 VFS/rootfs 读文件），
网络驱动（`/drivers/k3/net /dev/eth0`）因此没被拉起。**已回退到 `/sbin/boot`** 保持可用状态。

下一步应查 `init` 的 `read_fs` 路径：它读 `/sbin/core` 与内核加载 init 自身用的是不同机制
（内核侧走 initrd 的 ext3 读；init 侧需要 VFS 或 `run_before_vfs` 的前置驱动），确认在真机
initrd 场景下该路径需要什么（是否要先起 `/drivers/ramfsd`、`/drivers/proc` 等）。

## 22. 2026-12-10 阶段 7 进展：平台数据 v2 + initrd 动态地址

为了让标准 `/sbin/init` 能读到 rootfs（它先试 `bsp_bootfs`，K3 是空桩；再退到
`bsp_sd_init()` → `arch_k3/src/sd.c`），修了三处：

1. `include/k3_platform.h`：平台数据加 `initrd_start` / `initrd_size`，版本 1→2，结构 64→80 字节。
2. `kernel/bsp/hw_info_arch.c`：把 FDT 解析出的 initrd 起止填进平台数据。
3. `system/libs/arch_k3/src/sd.c`：原来把 initrd 物理地址**硬编码成 QEMU 的 `0x130000000`**，
   真机上 U-Boot 会重定位到 `0x3f7d7b000` → 改为从 `sys_info.platform_data` 动态取。
4. `kernel/kernel/include/sysinfo.h`：`PLATFORM_DATA_SIZE` 64 → 128（否则内核拷 80 字节进 64 字节缓冲，
   用户态拿不到 initrd 字段，`k3_sd_init()` 直接返回 -1）。

结果：标准 init 不再报 `init: read_fs failed (/sbin/core)`，但启动后**一直静默**
（用户态输出观察不到，内核与 UART 中断正常）。调试期已把 `arch_init_program()` 切回
`/sbin/boot` 保持可验证状态；切成 `/sbin/init` 只需改一行再重建内核与 blob。

**顺带**：SD 卡现在能识别了——`[K3] SDHC card ready rca=0xb36c0000 sectors=61074432`、
CID/CSD 读出（此前探测报 `cmd=8 error=0x1` 是探测时序问题，不是无卡）。

当前已验证（`/sbin/boot`）：AIA ready → 8 核 + IPI → user init online → GMAC 平台数据 →
UART 中断端到端 `uart rx=0x41`（稳定复现）。

## 23. 2026-12-10 阶段 7 完成：标准 init 真机起到 root shell

`arch_init_program()` 用 `/sbin/init`，真机灌包后标准 init 全链路跑通：
core/vfsd/sdfsd → k3_uartd(/dev/tty0) → timerd/nulld/piped/ramfsd → sessiond →
session → login → root 登录 → 交互 shell（`pwd`、`ls /`、`uname -a` 均正常，
`uname -a` = `Ewok micro-kernel OS, spacemit-k3, V 0.01`）。

### 23.1 真正根因：新线程继承父任务 TLS 块（内核 bug）

阶段 7 的"静默"不是 init/readfs 问题，而是 **vfsd 的 hashmap key 被确定性破坏**：
`/drivers/k3/k3_uartd` 的 `stat` 恒 -1，驱动起不来。逐层 klog 定位到：

- vfsd 节点 9/16/29/37 的 hashmap key 字符串**共用同一块堆地址 `0x34020`**，
  内容被后写入的 key 覆盖 → `vfs_get_node_by_id()` 命中失败。
- 在自定义分配器 trunkmem 里追踪 `0x34020`：它被反复 free→realloc，free 的调用者
  是 `__ewok_emutls_thread_exit`（线程退出清理 TLS）。`0x34020` 正是一个 32 字节
  `emutls_block_t`。
- 根因在 `sys_thread` → `kfork(TASK_TYPE_THREAD)`：riscv 的 `context_t` 含 `tp`
  寄存器（trap frame 保存/恢复），kfork 直接 memcpy 父上下文，**新线程继承了父任务的
  `tp`（emutls 块指针）**。线程退出时 `__ewok_emutls_thread_exit` 把**父任务的块**
  free 掉；该块被复用为 vfsd key 后又被下一次线程退出 free —— double-free/UAF。
  aarch64 靠 `proc_switch` 的 TLS hook + `tls_base=0` 规避，riscv 两者皆无。

修复（按功能归宿：公共层弱钩子 + 架构层 override）：
- `kernel/kernel/include/kernel/proc.h` / `src/proc.c`：新增弱钩子
  `arch_proc_thread_tls_reset(context_t*)`（默认空操作），在 `kfork_raw` 线程分支
  置 `child->tls_base=0` 并调用它。
- `kernel/platform/riscv/arch/common/src/proc_arch.c`：强 override 把 `ctx->tp=0`。
  新线程从空 TLS 起步，`emutls_self()` 自行分配独立块。

### 23.2 控制台：session 缺 `-t`、缺 sessiond、RX 归用户态

驱动起来后仍无控制台，依次修了三处（均在板级/用户态）：
1. `system/etc/init.rd`：`session -r` → `session -r -t /dev/tty0`。缺 `-t` 时
   session 不把 login 的 stdio 接到 tty0，login 读 EOF 反复重启。
2. init.rd 补 `@/bin/ipcserv /sbin/sessiond`：login 的 `session_check()` 经 IPC
   查 sessiond，缺它鉴权恒失败。
3. UART RX 归属：内核 `k3_uart_irq` 原先在 `irq_get_arch` 里读走 RBR（调试回显），
   把字节从用户态 k3_uartd 抢走。改为内核只 claim 不消费；k3_uartd 用 `loop_step`
   每 3ms 轮询 LSR.DR 读 RBR 进环形缓冲 + `vfs_wakeup`。内核侧仅使能 UART
   IER.ERBFI+MCR.OUT2 让字节 latch 进 RBR，**不使能 AIA 源 42**。
   原因：K3 APLIC level 源 MSI 在 claim+disable+re-enable 后不再重新触发（实测仅首
   字节中断有效），轮询最稳；不开源 42 也避免无人读 RBR 的中断风暴。

### 23.3 GMAC（阶段 9）：总线 stall 已修，DMA 复位待完成

`net` 探测原先会 stall 总线挂死整个启动。逐层 klog + 对照本地 Linux 6.18
（`drivers/clk/spacemit/ccu-k3.c`、`drivers/reset/reset-spacemit.c`、
`drivers/net/ethernet/stmicro/stmmac/dwmac-spacemit-ethqos.c`）定位并修了三处
（均在 `system/libs/bsp/src/bsp_eth.c`）：

1. **APMU 页偏移丢失（根因）**：`SYS_MEM_MAP`→`map_pages` 把物理与虚拟地址都
   `ALIGN_DOWN` 到页边界。GMAC/UART 物理基址页对齐（偏移 0），但 APMU
   `0xd4282800` 页内偏移 `0x800`，映射后 `_apmu_base+0x3ec` 实际打到
   `0xd42823ec`（错址，读 `0xffffffff`），GMAC 时钟从未真正打开。修复：
   `_apmu_base = K3_APMU_VA + (apmu_paddr & 0xfff)`（GMAC 同理补偏移）。
2. **时钟门控位错**：`APMU_EMAC1_CLK_RES_CTRL`(0x3ec) 的 bit0=bus clk(写1开)、
   bit8=rgmii_tx clk(写1开)、bit14=ref clk(反相,写0开)、bits[4:3]=PHY 接口
   (RGMII=01)。原代码只写 `|0x08`（仅 PHY 接口），没开 bus clk → 访问 GMAC stall。
3. **复位未解**：bit1=复位（低有效，写 1 解复位，对照 `RESET_APMU_EMAC1`）。
   按 assert→delay→deassert 时序：先 `&~0x401a|0x0109`（开时钟、保持复位），
   usleep 后 `|0x02` 解复位。

修后 GMAC feature 寄存器正常读出（`1a7d73f7 219679a6 14d30c3`），**不再 stall**，
net 探测失败也能优雅退出，标准 init 照常起到 root shell（init.rd 已重新启用 net）。

**已解决（2026-12-10）：GMAC 驱动 bring-up 成功，eth0 注册，PHY link up 1000Mb/s 全双工。**

- **DMA 软复位**：补齐 GMAC pinmux（pinctrl@`0xd401e000`，MFPR=pin×4，RGMII 数据脚
  pin21..35→func1、pin37→func0 GPIO）+ IO 电源域 1.8V（io_pd@`0xd401e800`+0x0c，
  写前经 APBC `0xd4015000`+0x50 解锁 ASFAR=0xbaba/ASSAR=0xeb10）+ 正确解复位 PHY
  （`snps,reset-gpios`=<bank1 offset5>，gpio@`0xd4019000` bank1 偏移 0x40 BIT5，
  active-low 拉低 20ms→拉高 100ms）后，`EQOS_DMA_MODE` SWR 能完成。PHY 复位脚拉低
  则 SWR 超时 → 证实 RGMII 下 DMA 软复位需 PHY 提供的 RXC，PHY 须先解复位起振。
- **MDIO 根因与解法**：GMAC MDIO master（寄存器 0x200）读 PHY 恒 `0xffff`；进一步
  发现 **GMAC 时钟使能后 GPIO bit-bang MDIO 也读 0xffff，时钟使能前 bit-bang 能读
  0x1c**。故 PHY 管理（ID/复位/链路）改用 **GPIO bit-bang MDIO**（MDC=pin33=bank1
  bit1，MDIO=pin34=bank1 bit2，两脚留 GPIO func0+上拉），且**全部 PHY MDIO 操作必须
  在 GMAC 时钟使能前完成**（bsp_eth_init 中 gmac_pinmux_phy_reset 之后、APMU 时钟
  写入之前）。bit-bang 读到 PHY ID 0x001c/0xc916（Realtek RTL8211F）。
- **phy_reset 勿做 BMCR 软复位**：PHY 已 GPIO 硬件复位起振，BMCR 软复位冗余且令复位
  期间 bit-bang MDIO 读 0xffff 致 poll 超时失败。phy_reset 直接写 BMCR
  ANENABLE|ANRESTART。phy_poll_link guard BMSR==0xffff/0（MDIO 失效）返回 -1。
- **链路**：接网线后 link up 1000Mb/s 全双工，MAC 18:66:96:a2:65:1d。无网线时链路
  down 不致命（默认千兆供 MAC 配置，eth0 仍注册）。

**剩余**：ARP/DHCP/ping/持续收发验收需用户态网络工具（最小 rootfs 无 ping/ifconfig/
dhclient），属网络功能验证，非驱动 bring-up 本身。GMAC 驱动 bring-up（eth0 注册 +
link up 1000Mb/s）已完成。

## 24. 2026-12-10 NVMe 驱动 bring-up 完成（PCIe port3 + WD SN520 2230）

**真机验证通过**：枚举 / identify / 读 / 写 / flush 全链路，16MB 流式读 **800 MB/s**
（Gen3 x1 接近理论上限）。盘：**PC SN520 NVMe WDC 128GB**（2230 M-Key，
serial 1943AB800959，fw 20220012，250069680×512B），挂在 **port3
（pcie@80c00000，Gen3 x1）**；port0（x4 M-Key 2280）空槽，link down 优雅跳过。

### 24.1 代码结构（全部板级，仿 8gen3 模式）

- `system/libs/bsp/src/pcie.c` + `include/bsp/pcie.h`：RC bring-up + 枚举 + BAR 分配，
  pcied 独占总线；客户端只读 `/dev/pcie0` 快照。
- `system/libs/bsp/src/nvme.c` + `include/bsp/nvme.h`：从 8gen3 移植的轮询式 NVMe
  （admin/IO 队列、PRP、MDTS 分块、流式读、APST 关闭、超时复位恢复）。
- `system/drivers/pcied/`：总线所有者守护进程；`system/bin/nvmetest/`：验证工具
  （info/read/bench/write，write 为保存-写图案-回读-恢复的非破坏性测试）。
- `bsp_nvme.c` 包装到共享 `bsp_nvme.h` 契约（sdfsd `-n` 可用，未接 rootfs）。
- init.rd：k3_uartd 之后加 pcied；kernel 侧无 NVMe 相关改动。

### 24.2 bring-up 序列（对照 Linux pcie-spacemit-k1.c + phy-k3-pcie.c + U-Boot）

pinctrl（perst/clkreq 脚复用）→ **PLL2 + pll2_d6 门控** → APMU 时钟/解复位 →
soft-reset toggle → PERST# assert → lane mux → PHY（PU cal + lane init + PLL lock）
→ 100ms → PERST# deassert → DBI RC 设置 → iATU（CFG0 + MEM + IB）→ LTSSM_EN →
DBI LNKSTA 等链路 → 100ms → 枚举。

### 24.3 踩坑清单（全部真机实测）

1. **slv 时钟父链是 PLL2，必须显式开启**（最隐蔽）：`pcieX_slv_clk` 父时钟 =
   pll2_d6。只开 APMU 门控位不够——PLL2 未使能/未锁定时，**CPU 读配置空间直接
   拖死总线**（DBI/ATU 访问却正常，极容易误判）。PLL2 寄存器在 APB pll syscon
   0xd4090000+0x118/0x11c/0x120（3GHz：SWCR1=0x0b3e2000，SWCR3|=0xa0558c8c，
   SWCR2|=BIT(16) 使能），锁定状态在 MPMU 0xd4050000+0x10 BIT(25)；d6 门控 =
   SWCR2 BIT(5)。
2. **配置访问必须用非 shift CFG0 + 逐次重编程 ATU**（Linux other_conf 路径）：
   K3 DT config 资源只有 64KB，Linux 不走 ECAM。cfg-shift 模式（无论 target 怎么
   填）在本 SoC 上读配置会挂总线。ATU region 0：cpu=config 基址，size 64KB，
   target=bus<<24|dev<<19|fn<<16，每次 BDF 变化完整重写 base/limit/target/ctrl
   并重新置 ENABLE。
3. **cfg 地址必须 4 字节对齐**：ECAM 分支漏掉 `reg & ~3` 时，16 位寄存器读
   （如 0x2e subsystem ID）产生非对齐 32 位访问 → data abort（access fault）。
4. **CRSSVE 必须开**（根口 RTCTL cap+0x1c bit0）：否则盘复位后初始化期间返回
   CRS，DWC 硬件重试会持有 AXI 总线。开了之后软件轮询 vendor id==0x0001 重试。
5. **lane mode 编码**：PORT_LINK_CONTROL(0x710) bits[21:16] = (1<<lanes)-1
   （x1=1、x2=3、x4=7）；写成 (1<<(lanes-1))-1 会让 x1 变 0（保留值）。
6. **phy_ahb "link" 块（port3=0x82a00000）读会挂总线**：链路判定改用 DBI PCIe
   cap LNKSTA 的 DLL-active（bit13）+ DEBUG0(0x728) LTSSM，完全不碰 link 块。
7. **X100 缓存维护用标准 Zicbom，不是 T-Head th.dcache.\***：th.dcache.cva 实测
   非法指令（TVAL=0x0295000b）。X100 是 RVA23（dtb isa-extensions 含 zicbom/
   zicbop/zicboz/svpbmt，cbom-block-size=64）。cbo.clean=0x0015200f、
   cbo.inval=0x0005200f、cbo.flush=0x0025200f（rs1=a0）。
8. **C906_EXTEND 的 PTE 位序对 X100 是错的**：开了之后早期启动即挂死
   （sys info done 之后）。X100 支持的是标准 **Svpbmt**（PTE[62:61]：01=NC、
   10=IO），不是 C906 的 bit61-63 编码。**最终修复**：riscv `set_pte_flags`
   实现标准 Svpbmt——MMIO(DEV)→IO、DMA 池(NOCACHE)→NC、RAM 保持默认缓存。
   DMA 页全系统无缓存别名，设备 DMA 天然一致，无需逐次 CMO，也消除了
   SMP 迁移时脏行写回覆盖设备数据的问题（此前 cacheable DMA + 显式 CMO
   方案在"写测试后跑流式读"时出现 PRP 被脏行覆盖 → NVMe 0x400b 错误 →
   内核踩坏指针）。QEMU 同样支持 Svpbmt，无需板级开关。
9. **DMA 用 32 位设备地址 + inbound ATU 翻译**：K3 DRAM 在 4G 以上
   （0x102000000），IB region 0 把设备 [0,2G) 映射到 CPU [4G,6G)，NVMe 驱动把
   所有交给设备的物理地址减 0x100000000（DMA 池须在前 2G，contig_phy_range=2G
   保证，驱动有越界检查）。
10. **Zicbom CMO 钩子保留**：rv64 `arch_cache_op`/`dcache_flush_range` 已实现
    cbo.clean/inval/flush（板级按 model 非 QEMU 置位 riscv_thead_cmo），供
    SYS_CACHE_OP 与内核 DMA 属性切换使用；Svpbmt NC 映射下对 DMA 页是空操作，
    作为属性未生效（menvcfg.PBMTE=0）时的兜底。

### 24.4 QEMU 行为

- pcied 两端口均优雅失败（PLL2 未建模，lock 超时），发布 0 设备快照，不阻塞启动。
- TCG 下完整启动到 login 约需 **100s+**（8 核仿真慢）；verify_qemu.sh 超时已改
  150s，markers 更新为当前汇总式 SMP/IPI 打印 + 标准 init 的 login。
- rootfs 里 llm 任务的 models/llama.gguf（770M）超出 64M 镜像：打包前临时移出
  （真机 blob 用 rsync --exclude=models 的副本打包）。

### 24.5 验证记录（20:22 真机，Svpbmt 最终构建）

```
k3 pcied: fn[1] port1 01:00.0 15b7:5004 class=010802 gen3 x1
nvme: ready PC SN520 NVMe WDC 128GB nsze=250069680 bs=512 max_xfer=524288 qd=64
read lba=0 blocks=1 ok, 1 ms        ← GPT 保护 MBR，55aa 签名正确
write test: pattern verified at lba=250065584
write test: original restored, PASS
bench: 16 MB in 20 ms = 800 MB/s    ← 写测试之后跑，顺序敏感场景已修复
bench: 64 MB in 80 ms = 800 MB/s
read lba=100000 blocks=256 ok, 1 ms ← PRP 列表路径
```

**剩余**：rootfs=nvme（sdfsd -n + kernel.conf）未接（当前 initrd 启动，AUTO 策略
SD 优先，NVMe 只作后备）；持续 IO 压测与掉电恢复未做。
