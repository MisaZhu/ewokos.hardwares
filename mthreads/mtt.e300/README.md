# MThreads MTT E300 (M1000 "Changjiang" SoC) EwokOS port

Step-by-step build / TFTP boot / driver verification guide (main repo):
`docs/benchmark/e300-step-by-step.md` (EN) and `e300-step-by-step.zh.md` (中文).

Status: **bring-up verified on real hardware** (2026-12-21). The kernel
BSP, minimal console user-space image and U-Boot boot bundle are implemented,
build cleanly, and boot on an M1000 AIMODULE reference board (64GiB module)
over U-Boot 2025.04 TFTP: 64GiB DRAM detected, 12 Cortex-A78 cores brought up
via PSCI, ext3 initrd mounted, serial login `root/root` and shell commands
work. Storage and networking bring-up and performance work is also verified:
eMMC 8-bit HS50 + ADMA2 (58.3GiB, 45.5MB/s sequential read), NVMe polled
driver read-only with cached 512KB transfers (Lexar 1TB, ~2.4GB/s), Cadence
GEM Ethernet with DHCP + ICMP and optimized UDP/TCP throughput (≈645 Mbps RX / ≈315 Mbps TX), I2C + PCA9555 expander, QSPI NOR flash
read-only (JEDEC `85 20 19`, verified against U-Boot reads), native
GPIO/pinctrl register driver, Renesas PCIe3 xHCI controller bring-up
(8 root ports ready; no USB device attached during test), and PWM fan daemon
(`/dev/fan`). GPU/display remain blocked on closed
vendor kernel drivers/secure firmware (details below).
Hardware baseline was extracted from the M1000 BSP device tree
(`m1000-aimodule.dts/.dtb`) and the U-Boot environment embedded in the stock
firmware image, then verified on the board. The M1000 ("Changjiang" / 长江)
heterogeneous SoC integrates an all-big-core Arm CPU + full-function MUSA GPU
+ dual-core NPU + VPU/DPU/ISP/Audio DSP.

## Module / SoC parameters (approximate)

| Item | Parameter |
| --- | --- |
| Module | MTT E300, 60 × 82 mm MXM 314-pin, –20 °C to +65 °C, up to 45 W |
| SoC | MThreads M1000 "Changjiang" (长江), CPU + GPU + NPU + VPU + DPU + ISP + Audio DSP |
| CPU | 8 × all-big-core Arm, up to 2.65 GHz per core (exact core IP / ARMv8 vs ARMv9 revision to verify) |
| GPU | Full-function MUSA-architecture GPU with Tensor Cores: 12 TFLOPS FP16 / 24 TOPS INT8 @ 1.5 GHz, 3 TFLOPS FP32 |
| NPU | 2 × programmable cores, 13.6 TOPS INT8 each @ 1.5 GHz (MTNN model format, MTC offline compiler) |
| AI compute (fused) | 50 TOPS INT8 dense / 12 TFLOPS FP16 / 3 TFLOPS FP32 |
| Memory | Unified CPU/GPU/NPU memory: 16 / 32 GB LPDDR5-6400 (102.4 GB/s) or LPDDR5X-7500 (120 GB/s); 64 GB variant LPDDR5X-8533 (136.5 GB/s) |
| Video encode | 1 × 8K@30 or 2 × 4K@60 or 4 × 4K@30, H.265/H.264/AV1/MJPEG |
| Video decode | 2 × 8K@30 or 8 × 4K@30 or 32 × 1080p@30, H.265/H.264/AV1/MJPEG |
| Camera ISP | Up to 32 MP, HDR |
| Display | Up to 4 × DP/eDP 1.4b outputs via DPU |
| PCIe | PCIe 5.0, 14 lanes total |
| Network | 2 × 10/100/1000M Ethernet (RJ45 on the reference carrier) |
| Security | On-chip root keys, hardware crypto engine, TEE; OP-TEE at secure EL2, secure boot with customer firmware signing |
| Stock software | Ubuntu 22.04 / ROS 2, Android 14 container, Windows VM; MUSA SDK (CUDA-compatible via musify), Torch-MUSA, vLLM-MUSA |
| Open source | Most of the BSP / IO drivers and software stack open-sourced via Gitee; GPU core driver and low-level security firmware remain closed |

## Porting notes

Points that matter for the EwokOS bring-up, in expected order of work:

- **Existing aarch64 base**: `kernel/platform/aarch64/arch/v8` already provides
  boot and system-level code; the M1000 BSP should build on it. The CPU is
  Arm-based but the exact core IP is not published — read MIDR on the real
  machine early to pin down the ARM architecture revision and page-granule
  support before committing to MMU assumptions.
- **Carrier board dependency**: the E300 is an MXM 314-pin module, not a
  standalone SBC. Bring-up needs an MT reference board (or equivalent
  carrier); the debug UART instance, load addresses, and boot chain must be
  discovered from the carrier's BSP/device tree, not assumed.
- **Boot handoff**: the stock chain runs secure boot firmware with OP-TEE at
  secure EL2, then Linux. EwokOS is device-tree based; extracting the BSP
  device tree from the open-source Gitee release is the cheapest early win.
  Whether EwokOS enters at EL2 or EL1 (and how OP-TEE/secure firmware is
  bypassed or coexisted with) is an open question for the real machine.
- **Interrupt controller**: GICv3 is expected for a modern Arm SoC of this
  class (as on 8gen3), to be confirmed from the BSP device tree; the existing
  GICv3 sysreg backend should be reusable if so.
- **SMP**: 8 homogeneous big cores; bring-up starts single-core, secondary
  cores via PSCI if the firmware provides it (to verify, cf. the raspi5
  PSCI CPU_ON work).
- **>4 GB memory**: 16–64 GB unified memory means every early-boot
  size/address computation must be 64-bit clean; the repo has a history of
  silent hangs from 32-bit overflow exactly at the 2^32 boundary (see the
  raspix ≥4 GB page-table fix).
- **Graphics**: framebuffer first via the DPU + DP/eDP output; the MUSA GPU
  core driver is not open-sourced, so GPU acceleration (g2d/graph, KUDA-class
  compute) is out of scope for the initial port and stays CPU-side. A
  reverse-engineering or vendor-collaboration track would be a separate
  later effort.
- **NPU**: the dual-core NPU (MTNN/MTNNRT stack) is the realistic long-term
  AI target given the closed GPU driver; the K3 A100 `kudacc`/LLM work is
  the closest in-repo precedent for wiring a non-GPU accelerator into the
  LLM inference path. Out of scope for bring-up.
- **Storage / network**: PCIe 5.0 NVMe is the natural storage target (the
  `orin.nano` M.2 NVMe driver is the in-repo reference); the dual GbE
  controller is the first NIC candidate for netd.

## Bring-up implementation (2026-12-21)

Verified hardware baseline (from the M1000 AIMODULE DT + stock firmware):

| Item | Value |
| --- | --- |
| Compatible / model | `m1000,aimodule`, "M1000 AIMODULE Board" |
| CPUs | `arm,cortex-a78` × 12 online (3 clusters: Aff2=0..2, Aff1=0..3, Aff0=0), PSCI 1.0 (SMC); U-Boot reports "Cortex-A78 x 12" (product doc's 8-core figure is not what the board/DTS expose) |
| DRAM | DT base `0x802000000`; real 64GiB module boots with 65504MB usable (`0x802000000..0x1800000000`), module-sized DT memory node is fixed up by U-Boot |
| GICv3 | GICD `0x1800000`, GICR `0x18c0000` (stride `0x20000`, 12 redistributors), timer PPI 11 (INTID 27), SGI0 IPI |
| Timer | ARM generic timer, 25 MHz (`clock-frequency = 0x17d7840`) |
| Debug UART | `serial@47000` ns16550a (`reg-shift=2`, 100MHz, SPI 280 -> INTID 312), Linux ttyS0 / U-Boot console |
| Other UARTs | `serial_mth@717000` uart0 (ttyMT0, SPI 263 -> INTID 295), uarts 1-6 disabled |
| U-Boot env | `kerneladdr=0x810200000`, `dtbaddr=0x810100000`, saved `initrdaddr=0x818200000` (template default was `0x812200000`; always use `${initrdaddr}`) |
| Reserved memory | ISP `0xAC0000000`+256M, CSI `0xAD0000000`+256M, ICC `0xAF0000000`, MCU1 `0xAF0080000`, ADSP `0xB00000000`+128M |
| Kernel FDT hand-off | U-Boot relocates the DTB near top of 64GiB RAM and passes its physical address in x0; `start.c` copies it to fixed stage `0x810040000` (early-window mapped) for the high-half parser |

Implemented layout (mirrors `qcom/8gen3`):

```text
include/mtt_e300_platform.h   平台共享头(内存/MMIO/UART/GIC/平台数据布局)
kernel/                       EwokOS 内核 BSP
  config.mk                   ARCH=aarch64 v8, LOAD_ADDRESS=0x810200000,
                              RAM_BASE=0x802000000, PAGE_SIZE=16k, SMP=no 默认
  mkos.lds.S                  .init 物理装载 + 高半区内核 + ARM64 Image 头
  bsp/e300_image_header.S     Arm64 Linux Image 头(flags BIT3、16K、text_offset=0)
  bsp/start.c                 早期页表(identity 0x810000000 64M + 高半区别名 + 低 64M MMIO)、FDT 拷贝
  bsp/fdt.c                   /memory、/chosen initrd、/model、/reserved-memory、memreserve 解析
  bsp/hw_info_arch.c          内存/MMIO/内核核心区/initrd 映射、kalloc 排除区
  bsp/uart.c, dbg.c           uart7 ns16550 轮询控制台(内核 + 早期)
  bsp/gic_v3.c, irq.c         GICv3 驱动与中断胶水
  bsp/timer.c                 ARM generic virtual timer (CNTV)
  bsp/core.c, ipi.c, smccc-call.S   PSCI CPU_ON (MPIDR Aff2/Aff1/Aff0)、SGI IPI
  bsp/sd.c                    内核 ext3 读盘钩子(从 U-Boot initrd 读取)
  bsp/early_vectors.S         VBAR 安装、MPIDR 核号解析
system/                       最小用户态系统
  make.inc, Makefile, libs/bsp, drivers/uartd, drivers/net,
  etc/basic(kernel.conf, init.ramfs.rd)
  libs/bsp/src: bsp_init/bsp_bootfs/bsp_sd/e300_emmc/bsp_nvme/bsp_eth/bsp_gpio/
                bsp_fan/bsp_i2c/bsp_pca9555/bsp_qspi/bsp_usb/xhci
boot/                         kernel.bin + initramfs.img 打包(ext3, 16MB)
```

公共/架构层改动(最小): `kernel/platform/aarch64/arch/v8/boot.S` 增加
`MTT_E300_BOARD` 分支(保存 U-Boot 传入的 x0 DTB 指针、EL2 下打开
ICC_SRE_EL2/清 CNTVOFF_EL2、核号解析)与 `system.S` 的 `__core_id` 改用
含 Aff2 的核号解析。

### 编译

工具链：`aarch64-none-elf-gcc`（PATH 内，同 8gen3）。

```bash
# 内核：默认 UP(SMP=no) -> kernel/kernel_up.bin；SMP -> kernel/kernel.bin
make -C hardwares/mthreads/mtt.e300/kernel
make -C hardwares/mthreads/mtt.e300/kernel SMP=yes

# 系统：共享 system/basic + 本机 libbsp/uartd -> system/build_aarch64/
make -C hardwares/mthreads/mtt.e300/system

# 启动包：boot/kernel.bin（默认取 SMP 内核）+ boot/initramfs.img
make -C hardwares/mthreads/mtt.e300/boot              # 默认 SMP
make -C hardwares/mthreads/mtt.e300/boot KERNEL_VARIANT=_up
```

### U-Boot 网络启动（TFTP）

将 `boot/kernel.bin`、`boot/initramfs.img` 与板级 DTB
`m1000-aimodule.dtb` 放入 TFTP 根目录，然后在 U-Boot 提示符下：

```text
tftpboot ${dtbaddr} m1000-aimodule.dtb
tftpboot ${kerneladdr} kernel.bin
tftpboot ${initrdaddr} initramfs.img
booti ${kerneladdr} ${initrdaddr}:${filesize} ${dtbaddr}
```

说明：内核 Image 头带 flags BIT(3) 且 `text_offset=0`，U-Boot `booti` 会把
镜像留在 `kerneladdr` 原位(不搬移到 DRAM 基址)，与 `LOAD_ADDRESS` 一致；
initrd 经 `booti` 参数由 U-Boot 写入 DTB `/chosen/linux,initrd-start/end`，
内核按 FDT 解析后作为自举 rootfs(ext3) 读取；`kernel.conf` 当前
`rootfs = self`，init 保留 boot RAMFS 并拉起 `/drivers/e300/uartd` 串口登录。

当前未验证/后续阶段：eMMC/NVMe 分区与持久 rootfs 切换、DPU/DP 显示、
第二路 GbE（硬件未初始化/无 PHY）、原生 SoC GPIO/pinctrl、NPU/加速器与
闭源 GPU 驱动(见下文)。


### 存储与网络第二阶段（2026-12-21）

- **eMMC（mmc0, Cadence SD4HC @ 0x738000）**：`system/libs/bsp/src/e300_emmc.c`
  按 SDHCI 6.00（SRS base `+0x200`）+ M1000 HRS 厂商寄存器实现完整独立初始化。
  关键点：识别阶段时钟用 `f_min = 200MHz / 2046 ≈ 97.75kHz`（不是 400kHz）；
  `HRS04/HRS05` 是成对的 PHY 更新选择/数据寄存器，legacy 时必须依次写入
  `(0x2004,0x00180000)`、`(0x2008,0x81a40040)`、`(0x200c,0x00a00004)`、
  `(0x2010,0)`、`(0x2080,0)`，置 `HRS09.bit0` 并等 `bit1` ready，再写
  `(0x2000,0x38000001)`，最后更新 HRS09/HRS10/HRS16/HRS07 为
  `0xf1c1800f/0x00020000/0x00000101/0x000e0001`；仅直接写最终 HRS 值会得到
  损坏的 OCR/CMD2 CRC 错误。高速模式（HS 50MHz 8-bit）沿用同一 PHY 序列，
  仅 `HRS10=0x00030000` 并置 `HC1.HISPD`。实测 OCR `0xc0ff8080`、容量
  `122159104 × 512B = 58.3GiB`、扇区 0 读取成功。当前 eMMC 用户区无分区表
  （全零），`bsp_sd_init()` 已接到 `e300_emmc_*`（含 multi-sector 回调），
  但尚未写分区表/写入测试（保留现状，避免破坏性操作）。
- **NVMe（PCIe1 M.2）**：`system/libs/bsp/src/bsp_nvme.c` 直接映射 pcie1 ECAM
  `0x34000000` 扫描 class `01/08/02`（`1d97:1602`），取 64-bit BAR0 物理
  `0x50000000` 映射后以 sys_dma 轮询队列驱动（admin 16 + IO 32，4KB PRP/PRP-list）。
  I/O bounce 使用 `dma_alloc_cached(512KB)` + `sys_cache_op(INVAL/CLEAN)`，
  单次传输上限按 MDTS 截到 512KB；实测 Identify 为 `Lexar SSD NQ7A1 1TB`，
  `nsze=2000409264`、512B LBA；只读读取 GPT（`EFI PART`）、Linux 分区 0
  LBA `0x800` 及 ext 超级块 magic `0x53ef` 成功。`bsp_nvme_*` 已接入
  `sdfsd -n` 接口，但真机仅做只读验证，未挂载/写入 stock NVMe rootfs。
- **Ethernet（gem0, Cadence MACB/GEM @ 0x734000）**：
  `system/libs/bsp/src/bsp_eth.c` 使用 64-bit DMA 描述符（`DMACFG=0x40200710`,
  `ADDR64=1`, RXBS=2048）与 `TBQP/RBQP + TBQPH/RBQPH`，128 项 TX/RX ring、
  cached sys_dma 缓冲 + 按帧 `sys_cache_op`，TX 描述符异步排队（不再逐帧
  等完成），MDIO 读 PHY BMSR 判断链路，MAC 取自 `SA1B/SA1T`
  （`ac:86:d1:10:0e:36`）。`system/drivers/net/net.c` 实现
  `NETDEV_RX_BATCH_V1` 批量收包（每 IPC 最多 32 帧）与约 1ms 自适应轮询；
  与共享 `system/network` 的 socket lib/netd 一起编入 initramfs 并由
  `init.ramfs.rd` 拉起；实测 DHCP 获得 `192.168.8.10/24`、网关
  `192.168.8.1`，从树莓派 `ping` 通。第二路 GEM（gem1 @ 0x736000）可读
  寄存器（MAC `ac:86:d1:10:0e:37`），但 U-Boot 未启用其时钟/引脚，
  MDIO PHY0–4 全无响应，判定该参考板第二网口未接线/未初始化，暂不提供 eth1。
- **GPU / 显示边界**：GPU `@0x800000` 可安全读取配置寄存器（`hwprobe` 读得
  `0x0a22220a 0xaa8a0200 ...`，DAA/misc 为 0），DPU `dc9x00@0x300000/0x404000`、
  DPTX/DSI 位于 SoC 内；AOSP vendor 目录里有 MUSA 固件/用户态（`musa.fw.*`,
  `mtfw-gen2_1.bin`, `libMUSA*.so`）和闭源内核模块 `mtgpu.ko`/`mt_ion.ko`/
  `mtdisp.ko`，但 GPU 核驱动、显示 DRM 驱动与安全固件加载依赖闭源
  SCP/TEE/厂商协议，公开资料不足以在 EwokOS 内初始化；U-Boot 自带的
  `m1000_dc_probe` 在同一板卡上也返回 `ret=1`（显示未启）。因此当前
  只做 GPU/DPU 寄存器探查记录，不伪称加速/显示可用；后续需厂商开放驱动
  接口或单独逆向/协作。

### 性能优化与剩余外设驱动（2026-12-22）

- **eMMC 性能优化（`e300_emmc.c`）**：
  - 去掉命令响应后的固定 `usleep(1000)`；用 CMD6 SWITCH（正确 access 位
    `3<<24`）切 8-bit 总线并回读 EXT_CSD 校验；以 CMD6 `HS_TIMING=1` +
    HRS10 HS 延迟 + 50MHz + `HC1.HISPD` 切 HS 模式；失败自动回退。
  - 实现 ADMA2 64-bit 传输（`HC1` DMA 选择 `0x18`，12 字节描述符，
    `TRAN+VALID=0x21`、末项 `END=0x23`，256KB 对齐缓存 bounce + cache
    maintenance），CMD17/CMD18 + Auto CMD12；初始化时用 CMD8 对比 PIO
    EXT_CSD 验证 ADMA payload，失败回退 PIO；`e300_emmc_read_sectors()`
    接入 libsd `sd_init_ex()` 多扇区路径。
  - 实测 1MB 单扇区读：初始 4015ms（511KB/s，含 1ms sleep）→ 去延迟
    524ms → 8-bit 231ms → HS 207ms → ADMA 93ms（约 11.0MB/s）；
    2MB 连续多块读：PIO 231ms（8.9MB/s）→ ADMA 45ms（45.5MB/s，
    8-bit HS 50MHz 理论 50MB/s 的约 91%）。写路径仍为单块 PIO，未做
    破坏性写入测试。
- **NVMe 性能优化**：cached 512KB bounce + `sys_cache_op`，MDTS 截断；
  64MB 只读基准：64KB 请求 40ms（约 1.6GB/s），512KB 请求 27–29ms
  （约 2.26–2.42GB/s）；`hwprobe` 正常模式仍校验 GPT/ext magic。
- **I2C 与 PCA9555（`bsp_i2c.c` / `bsp_pca9555.c`）**：按 U-Boot mt_i2c
  寄存器协议实现 M1000 I2C host（`CTRL=0x21e`、`TIMEOUT=0xfff`、状态轮询、
  RX/TX FIFO、CMD `0x34`/`0x38`），支持 probe/read/write/write-read。实测
  i2c7@0x70a000 上 PCA9555@0x24：输入/输出 `ffff/ffff`、极性 `0000`、
  方向 `fbff`（与 U-Boot 参考一致），写回相同配置再读回校验通过；i2c5
  上 RT5672@0x1c 可 probe/读取（`00 02 02...`）；i2c6(0x3a)/i2c11(0x2c)
  无设备响应。轮询从 100us 睡眠改为短自旋+10us 睡眠后，PCA9555
  write+read 延迟 231us → 136us（1000 次读基准）。
- **USB xHCI（PCIe3 Renesas 1912:0014）**：`bsp_usb.c` + `xhci.c`（移植自
  x86 PCI xHCI）扫描 pcie3 ECAM，映射 64-bit BAR0 物理 `0x70000000`
  到 0x6a000000 设备映射；控制器能力：xHCI 1.0、8 root ports、32 slots、
  AC64=1、CSZ=64；U-Boot 已从 QSPI 0x6a0000 加载 Renesas 固件。初始化
  成功，No-Op 命令返回 `CC_SUCCESS (1)` 证明命令环/事件环/DMA 可用
  （`xhci ready ports=8 slots=32 connected=0`），共享 `usbhostd` /
  `hid_keybd` / `hid_moused` 已编入 initramfs 并在 `/dev/usb0`、`/dev/keyb0`、
  `/dev/mouse0` 运行；板卡测试时 8 个根端口均无设备接入（CCS=0），因此
  设备枚举/HID 报告路径待接入 USB 设备后验证；bulk/MSC/BT 暂为 stub。
- **Ethernet 吞吐优化（gem0，`bsp_eth.c` + `drivers/net/net.c`）**：
  - 驱动改为 128 项 TX/RX ring、cached sys_dma 缓冲 + 按帧
    `sys_cache_op(INVAL/CLEAN)`（修复了整段 invalidate 在高速下偶发
    旧缓存数据拼帧导致的 IP 长度错误）、TX 描述符异步排队（不再逐帧
    等完成）；net 守护实现 `NETDEV_RX_BATCH_V1` 批量收包（每 IPC 最多
    32 帧）和约 1ms 自适应轮询，并将原先 16 项 ring/非缓存缓冲/10ms
    轮询替换掉。新增 `/bin/nettest udp-tx/udp-rx/tcp-tx/tcp-rx` 工具。
  - 树莓派侧对测（千兆直连 192.168.8.1 ↔ 192.168.8.10，`bad=0` 校验
    负载）：优化前 UDP TX ≈237 Mbps、UDP RX ≈190 Mbps（高速突发丢包明显）、
    TCP RX ≈194–249 Mbps 且偶发 IP 长度错误、TCP TX ≈141 Mbps；优化后
    **UDP TX ≈315 Mbps（Pi 收齐 84,380/84,380 包，零丢包）**、
    **UDP RX ≈645 Mbps（3 秒 172,761 包，bad=0；驱动 `dropped=0 rxe=0`，
    剩余丢包点在 netd socket 队列）**、**TCP RX ≈304 Mbps（115 MB 逐字节
    收齐，bad=0）**、**TCP TX ≈143 Mbps**。当前 TX 上限主要来自 netd
    逐包 socket/IPC 调度，而非 GEM DMA。
- **QSPI NOR Flash（`mt-qspi` @ 0xc16000，`py25q256hb` 32MiB）**：
  `bsp_qspi.c/.h` 按 U-Boot mt_qspi 寄存器序列实现只读后端（不暴露
  erase/write，避免误写固件）：读 JEDEC ID 得 `85 20 19`；读 flash
  `0x6a0000` 起 64 字节（及 13 字节非对齐尾段）与 U-Boot `sf read`
  参照逐字节一致（`aa 55 bb 2a 14 00 f6 00 ...`）。`hwprobe qspitest`
  可复测。
- **原生 GPIO/pinctrl（`bsp_gpio.c`）**：从 U-Boot 控制 DTB 还原寄存器口径：
  pinctrl sm `0x41000` / peri `0x702000`；gpio_sm `0x41500` / gpio_peri
  `0x702500`；每脚 pad 配置在 `pinctrl + local*4`，2-bit function-value
  在 `pinctrl + 0x400 + (local/16)*4`（0=GPIO），GPIO 位图在 GPIO 块
  `+0x00` 输出值、`+0x40` 方向（1=input / 0=output）、`+0x60` 输入电平
  （32 pin/word）。实现 `bsp_gpio_init/config/pull/write/read`；真机
  `hwprobe gpioprobe` 在 U-Boot DTB 标为 GPIO 的 pin6 / pin93 上验证：
  `in=1 -> output(same=1) -> restored=1`，未驱动未知电平。
- **其他边界**：U-Boot 控制 DTB 中 SoC 原生 USB usb0–usb3 均 disabled，
  读其寄存器会挂起（时钟/PHY 未开），未实现；I2C6 键盘、I2C11 触控板/
  AI 传感等 AIMODULE 参考板未接设备；eMMC/NVMe 写入与分区/持久 rootfs
  仍保持未做破坏性测试。GPU/DPU 闭源边界不变。

### 真机验证记录（2026-12-21）

- 通过 TFTP 加载 `kernel.bin` + `initramfs.img`（`booti` 原地运行，无搬移），
  内核打印 `[E300] x0=<relocated dtb> fdt ok`、`phy mem size 65504 MB`、
  `allocable mem info ... (64568 MB)`，rootfs 由 initrd 挂载，`login: root/root`
  进入 `/bin/shell`。
- `uname -a` -> `Ewok micro-kernel OS, M1000 AIMODULE Board, V 0.01`；`sysinfo`
  显示 `12 cores`、`managed 63.1G`、`free 62.8G`；`ps` 显示 init/core/vfsd/sdfsd/
  timerd/ramfsd/logd/uartd/sessiond/session/shell 分布在 core 0–11 上。
- SMP 档由 PSCI CPU_ON 拉起 CPU1–11（OP-TEE 对每个从核打印 `Secondary CPU N
  switching to normal world boot`），12 核全部进入 EwokOS 调度。
- 已知易错点：`-fPIC` 下 `.init` 里默认可见性的全局变量会经高半区 GOT 访问
  （物理早期不可达），必须 hidden 或使用固定物理暂存；U-Boot 已把 DTB 迁到
  0x17bebbe000 一类高地址，不能假设仍留在原 `dtbaddr`。

## MCP debug workflow (M1000 AIMODULE reference board)

Verified on 2026-12-21 on an M1000 AIMODULE reference board (U-Boot
2025.04) using the `bb` board-pxe MCP service on a Raspberry Pi debug host.

### Environment

| Item | Value |
| --- | --- |
| Debug host | Raspberry Pi (`raspi-mcp`, `10.91.8.83`) |
| MCP service | `board-pxe-mcp.service` (root), TCP `10.91.8.83:8899`, line-delimited JSON-RPC; Web UI on `:8800` |
| Target UART | CP2102N on the Pi as `/dev/ttyUSB0`, 115200 8N1 |
| Reset / power | Pi sysfs GPIO: reset BCM19 (header pin 35, active-low 100 ms pulse), power BCM26 (header pin 37); `hw_reset {"via":"gpio"}` selects the Raspi adapter |
| TFTP server | Pi `eth0` `192.168.8.1`; U-Boot `eth0` (`ethernet@734000`) static `192.168.8.10/24`; files in Pi `pxe/tftp/` (`Image`, `m1000-aimodule.dtb`) |

The board has two GMACs, but this U-Boot only instantiates `eth0`
(`ethernet@734000`); the network cable must be on that port. The firmware has
`tftpboot`/`bootp`/`ping` but no `pxe`, `sysboot`, `wget`, or `dhcp` commands,
so the verified network boot path is static-IP TFTP rather than standard PXE.

### Calling the MCP tools over TCP

The service can be called with a small line-delimited JSON-RPC client (one
connection per invocation is sufficient):

```bash
cat > /tmp/mcpq.py <<'EOF'
import json, socket, sys

HOST, PORT = "10.91.8.83", 8899

def rpc(f, i, method, params=None):
    req = {"jsonrpc": "2.0", "id": i, "method": method}
    if params is not None:
        req["params"] = params
    f.write((json.dumps(req) + "\n").encode())
    while True:
        line = f.readline()
        if not line:
            raise RuntimeError("MCP EOF")
        msg = json.loads(line)
        if msg.get("id") == i:
            return msg

s = socket.create_connection((HOST, PORT), timeout=120)
f = s.makefile("rwb", buffering=0)
rpc(f, 1, "initialize", {
    "protocolVersion": "2025-06-18",
    "clientInfo": {"name": "mtt-e300-debug", "version": "0"},
    "capabilities": {},
})
f.write((json.dumps({"jsonrpc": "2.0",
                     "method": "notifications/initialized"}) + "\n").encode())
tool = sys.argv[1]
args = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
res = rpc(f, 2, "tools/call", {"name": tool, "arguments": args}).get("result", {})
print(res.get("content", [{}])[0].get("text", ""))
sys.exit(1 if res.get("isError") else 0)
EOF

python3 /tmp/mcpq.py hw_status '{}'
python3 /tmp/mcpq.py serial_control '{"action":"status"}'
python3 /tmp/mcpq.py serial_log '{"action":"read","lines":50}'
```

Tools used in this flow: `hw_status`, `hw_reset`, `serial_control`,
`serial_log`. Send U-Boot/shell input with
`serial_control {"action":"write","text":"...","eol":"cr"}`; read output from
the Pi serial cache with `serial_log {"action":"read","lines":N}`.

When polling `serial_log`, deduplicate by `(timestamp, text)` instead of
filtering strictly on `since`: multiple serial lines can share the same
millisecond timestamp. Wait loops must stop on both success markers
(`U-Boot>`, `m1000 login:`) and terminal failure markers (`Starting kernel`,
`Kernel panic`, `Bad Linux ARM64 Image magic!`, `TFTP error`, etc.).

### Reset and enter the U-Boot prompt

```bash
# 1) Verify the debug path, then reset the target via the Pi GPIO adapter
python3 /tmp/mcpq.py hw_status '{}'
python3 /tmp/mcpq.py hw_reset '{"via":"gpio"}'

# 2) Poll serial_log; when "Press <SPACE> key to stop autoboot in  2s"
#    appears, immediately send spaces (no EOL) to break autoboot
python3 /tmp/mcpq.py serial_control '{"action":"write","text":" ","eol":"none"}'
# wait until the prompt "U-Boot>" appears in serial_log
```

The 2 s stop window is easy to miss if polling is slow; read the tail of the
serial log with ~40 ms polling and react as soon as the `Press <SPACE>` line
appears. If the window is missed, the configured TFTP boot runs or the default
boot falls back. Do not use the U-Boot `reset` command on this board: it
printed `resetting ...` and hung until a GPIO19 reset from MCP; always reset
through `hw_reset`.

### Verified U-Boot boot configuration

```text
tftpblocksize=1468
tftpwindowsize=1
netretry=no
tftptimeout=1000
tftptimeoutcountmax=2
preboot=confirm; run fanboot
bootcmd=run netboot; autoboot
netboot=echo Network boot via TFTP from ${serverip}: dtb=${dtb} kernel=${kernel}; mw.l ${dtbaddr} 0 1; mw.l ${kerneladdr} 0 1; tftpboot ${dtbaddr} ${dtb}; tftpboot ${kerneladdr} ${kernel}; run nvmeparam; booti ${kerneladdr} - ${dtbaddr}
```

- `tftpblocksize=1468` + `tftpwindowsize=1` are required for usable speed:
  the default 512-byte blocks measured ~18.6 KiB/s; with these values the
  27 MB `Image` loads at ~0.8–1 MiB/s.
- This U-Boot build's shell has no `if`, `then`, or `&&`/`||` operators;
  semicolon-separated commands continue after a failed command. The fallback
  is therefore built around `booti` validation: the kernel and DTB magic
  headers are zeroed before TFTP, so if TFTP fails (no link, timeout, or
  server `File not found`), `booti` fails with `Bad Linux ARM64 Image magic!`
  and execution falls through to the built-in `autoboot` command. `autoboot`
  scans `/boot/` on NVMe, finds `vmlinuz-6.6.10`, and loads its matching DTB
  from `/usr/lib/linux-image-6.6.10/m1000/${dtb}`.
- Verified: normal TFTP reset reaches the Ubuntu 22.04.4 login prompt; an
  unreachable TFTP server falls back after about 45 s (20 s ARP timeout per
  file); a missing file (`TFTP error: 'File not found'`) falls back in a few
  seconds. `autoboot` is a built-in command; `run autoboot` is wrong because
  there is no env variable of that name.
- The TFTP-booted kernel is the AOSP prebuilt 6.6.98-android15 `Image` with
  `m1000-aimodule.dtb` and the NVMe root `/dev/nvme0n1p2`. Because the rootfs
  `/lib/modules` tree is for the original 6.6.10 kernel, module-dependent
  services (NetworkManager, D-Bus, GDM) fail after TFTP boot, while ttyS0 login
  and the root filesystem are usable.

### Fan control in EwokOS (`fand` + `bsp_fan.c`)

`/drivers/fand` registers `/dev/fan`; `bsp_fan.c` drives `pwm1 @ 0x701000`
channel 2 using **32-bit MMIO RMW only** (8/16-bit writes to this block raise
`SError` on the E300). Period is the low 16 bits of word `0x0c`
(`period = value * 10 ns`, 10000 ns at the 25 kHz lower bound from U-Boot);
duty is bits 23:16 of word `0x14` (byte offset `0x16`), inverted on the
carrier: `raw = round((100 - percent) * 256 / 100)`. Verified on real
board via `devcmd /dev/fan speed N` / `status`: period `10000 ns`,
0% -> `raw=0xff`, 30% -> `0xb3`, 100% -> `0x00`, `enabled=1`.

### Fan PWM control via U-Boot (historical reference)

The fan is on `pwm1@701000` channel 2 (PWM6). U-Boot's control DTB leaves
`/pwm@701000` disabled, so it must be enabled and bound before the `pwm`
command works:

```text
setenv fanboot 'fdt addr ${fdtcontroladdr}; fdt set /pwm@701000 status okay; bind /pwm@701000 mthreads_pwm; pwm config 0 2 10000 7000; pwm enable 0 2'
setenv preboot 'confirm; run fanboot'
saveenv
```

The PWM output is inverted on this board: effective fan speed is
approximately `100% - register_duty`. With a 10000 ns period (100 kHz):

| Desired fan speed | Register duty (`duty_ns`) | Raw 8-bit value |
| --- | --- | --- |
| 50% | 5000 | `0x80` |
| 30% | 7000 | `0xb3` |
| 20% | 8000 | `0xcd` |

Verify from U-Boot with `md 0x701000 6`: the last word contains channel
duties in bytes 0..3, so 30% fan speed (`7000 ns` register) reads byte 2 as
`0xb3`. After Linux boots, `/sys/class/pwm/pwmchip0/pwm2` reports the same
setting (`period=10000`, `duty_cycle≈6992`, `enable=1`); Linux does not reset
it. Note that the early boot entry table initially leaves the fan at ~50%
(`0x80`) until U-Boot's `preboot` executes `fanboot`; to change the
power-on-early-boot value itself would require editing the entry table,
not just U-Boot environment.

## References

- [MThreads MTT E300 product page](https://www.mthreads.com/product/E300)
- [MTT E300 product overview (docs, v1.6.0)](https://docs.mthreads.com/e300/version-1.6.0/e300-doc-online/product_overview/) — module spec table, M1000 SoC structure, BSP/driver architecture, open-source release model
- [NVIDIA DGX Spark README](../../nvidia/dgx.spark/README.md) — sibling pre-port notes for another unified-memory Arm AI SoC
- [SpacemiT K3 README](../../spacemit/k3/README.md) — in-repo precedent for bringing a non-GPU AI accelerator (A100 cores) into the EwokOS LLM path