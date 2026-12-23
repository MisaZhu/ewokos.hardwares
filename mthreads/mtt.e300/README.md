# MThreads MTT E300 (M1000 "Changjiang" SoC) EwokOS port

Step-by-step build / boot media / driver verification guide (main repo):
`docs/benchmark/e300-step-by-step.md` (EN) and `e300-step-by-step.zh.md` (中文).

Status: **bring-up verified on real hardware** (2026-12-21). The kernel
BSP, minimal console user-space image and U-Boot boot bundle are implemented,
build cleanly, and boot on an M1000 AIMODULE reference board (64GiB module)
from U-Boot 2025.04 boot media: 64GiB DRAM detected, 12 Cortex-A78 cores brought up
via PSCI, ext3 initrd mounted, serial login `root/root` and shell commands
work. Storage and networking bring-up and performance work is also verified:
eMMC 8-bit HS50 + ADMA2 (58.3GiB, 45.5MB/s sequential read), NVMe polled
driver read-only with cached 512KB transfers (Lexar 1TB, ~2.4GB/s), Cadence
GEM Ethernet with DHCP + ICMP and optimized UDP/TCP throughput (≈645 Mbps RX / ≈315 Mbps TX), I2C + PCA9555 expander, QSPI NOR flash
read-only (JEDEC `85 20 19`, verified against U-Boot reads), native
GPIO/pinctrl register driver, Renesas PCIe3 xHCI controller bring-up
(8 root ports ready; no USB device attached during test), and PWM fan daemon
(`/dev/fan`). GPU MCU firmware initialization, MTMMU v4 user page
tables and CDM job submission are verified through the EwokOS BSP. The third
physical DP output (DPTX0 / DP0) drives a 1920x1080 xwin desktop (`xserverd`,
`misa` WM, `statusbar`, `xlauncher`) and `fbdisplayd`; the shared 2D service
(`g2dd`, `/dev/g2d`) runs with the AArch64 NEON backend. A MUSA-compiled
raytraced cube kernel job bundle runs on the M1000 GPU and is displayed by
the `gpucube` xwin app; portablegl GLES2 demos (`cube`, `teapot`, `3ddemo`,
`matrix`, `Fireworks`, `imgui_demo`) also run on the M1000 GPU through the
captured `pgl_m1` job bundle (`Renderer: GPU`). The GPU path is precompiled
job bundles plus a precompiled-kernel portablegl back end, not a general
MUSA/GLES compiler stack yet (details below).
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
- **Graphics**: the board has four DP outputs and no onboard panel. The
  third physical DP interface maps to DPTX0 (`0x508000`) / PHY0 (`0x514000`)
  / DPU0 (`dc9x00@0x300000`) and is currently driven at 1920x1080 by
  the xwin desktop (`xserverd` + `misa` WM + `fbdisplayd`/`g2dd`); U-Boot
  trains DP0 before handoff and the EwokOS BSP repoints the DC0 primary
  plane (see below). Other DP outputs and full EwokOS DP link
  training/hotplug remain follow-up work. The shared `g2dd` service
  (`/dev/g2d`) is wired with the AArch64 NEON 2D backend; `bsp_g3d` runs the
  M1000 `pgl_m1` portablegl geometry kernel bundle (`bsp_cl` still declines).
  Reverse engineering of
  the stock Ubuntu M1000 GPU stack restored MCU firmware startup, MTMMU v4
  user page tables, CDM submission and a GPU-rendered 3D cube job bundle
  (`gpucube`, see below); a general in-EwokOS MUSA driver/compiler or
  arbitrary GLES2 GPU offload remains follow-up work.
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
  bsp/early_vectors.S         VBAR 安装、arch_boot_entry/arch_el2_boot_init/arch_core_id 钩子
system/                       用户态系统(基础服务 + xwin 桌面 + DP0/g2dd + GPU cube)
  make.inc, Makefile, libs/bsp, drivers/{uartd,net,fand,fbdisplayd}, etc/{basic,gui,xwin}
  bin/{hwprobe,nettest,gpucube}  板级探针、网络测试、GPU 3D cube 应用
  firmware/mthreads/           mtfw-gen2_1.bin + cube/、pgl_m1/ GPU 作业 bundle
  libs/bsp/src: bsp_init/bsp_bootfs/bsp_sd/e300_emmc/bsp_nvme/bsp_eth/bsp_gpio/
                bsp_fan/bsp_i2c/bsp_pca9555/bsp_qspi/bsp_usb/xhci/bsp_disp/bsp_gpu/
                bsp_g2d/bsp_g3d/bsp_cl
  etc/xwin/init.rd             xwin 桌面 profile(g2dd/displaymand/fbdisplayd/fontd/
                               xserverd/misa WM/statusbar/xlauncher/gpucube)
boot/                         kernel.bin + initramfs.img 打包(ext3, 80MB)
```

公共/架构层改动: 通过 aarch64 arch 的弱钩子在平台代码中实现
（`arch_boot_entry`/`arch_el2_boot_init` 位于 `bsp/early_vectors.S` 的
`.init`，`arch_core_id` 位于 `.text`）：保存 U-Boot 传入的 x0 DTB 指针、
解析含 Aff2 的核号、EL2 下打开 ICC_SRE_EL2/清 CNTVOFF_EL2；主树
`boot.S`/`system.S` 不包含板级宏守卫。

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

### 启动介质安装与 U-Boot 启动（TFTP）

将 `boot/kernel.bin`、`boot/initramfs.img` 与板级 DTB
`m1000-aimodule.dtb` 安装到启动介质根目录（已验证路径为 U-Boot 的 TFTP
根目录），然后在 U-Boot 提示符下：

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

当前未验证/后续阶段：eMMC/NVMe 分区与持久 rootfs 切换、其余显示输出
（DPTX1-3、完整 DP 链路训练/热插拔）、第二路 GbE（硬件未初始化/无 PHY）、
NPU/加速器，以及通用 MUSA 驱动/编译器和任意 GLES2 着色器的 GPU 卸载。
第三物理 DP 口上的 1920x1080 xwin 桌面、`/dev/g2d`（NEON 后端）与 M1000 GPU
渲染的 3D cube 作业（`gpucube`）已验证（见“显示、X 桌面与 g2d 通路”及
“GPU 固件、用户页表与 3D cube 作业”两节）。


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
  等完成），MDIO 读 PHY BMSR 判断链路，MAC 取自 `SA1B/SA1T`。
  `system/drivers/net/net.c` 实现
  `NETDEV_RX_BATCH_V1` 批量收包（每 IPC 最多 32 帧）与约 1ms 自适应轮询；
  与共享 `system/network` 的 socket lib/netd 一起编入 initramfs 并由
  `init.ramfs.rd` 拉起；实测通过 DHCP 获得地址与网关，同网段主机可
  `ping` 通。第二路 GEM（gem1 @ 0x736000）可读寄存器，但 U-Boot 未启用
  其时钟/引脚，MDIO PHY0–4 全无响应，判定该参考板第二网口未接线/
  未初始化，暂不提供 eth1。
- **GPU / 显示边界**：第三物理 DP 口（DPTX0 `0x508000` / PHY0 `0x514000` /
  DPU0 `0x300000`）上已运行完整 xwin 桌面（`xserverd` + `misa` WM +
  `statusbar`/`xlauncher`）与 `fbdisplayd`，`g2dd` 与 `/dev/g2d` 接入共享
  AArch64 NEON 2D 后端。GPU 侧已完成 MCU 固件启动、MTMMU v4 用户页表、
  CDM 作业提交，以及 MUSA 编译的 3D cube 内核作业 bundle（`gpucube` 在
  xwin 窗口实时旋转显示）；`/apps/opengl/cube/cube`（portablegl）已编入
  RAMFS，并在 M1000 GPU 上运行（`Renderer: GPU`）；`bsp_g3d` 接入
  `pgl_m1` 预编译几何内核 bundle，`bsp_cl` 仍返回不支持。其他
  DPTX/DPU 输出、EwokOS 自主 DP 链路训练/热插拔尚未实现；GPU 仍不是通用
  MUSA 驱动/编译器栈，任意 GLES2 着色器的 GPU 加速也未实现。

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
  - 主机侧对测（千兆直连，同网段主机 ↔ 板卡，`bad=0` 校验负载）：优化前
    UDP TX ≈237 Mbps、UDP RX ≈190 Mbps（高速突发丢包明显）、
    TCP RX ≈194–249 Mbps 且偶发 IP 长度错误、TCP TX ≈141 Mbps；优化后
    **UDP TX ≈315 Mbps（主机收齐 84,380/84,380 包，零丢包）**、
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
  仍保持未做破坏性测试。第三物理 DP 口上的 xwin 桌面、`/dev/g2d` 与 GPU
  3D cube 作业已验证（见下节），其余 DPTX/DPU 显示输出未接入。

### 显示、X 桌面与 g2d 通路（第三物理 DP 口 + /dev/g2d，2026-12-22/23）

- **硬件与物理口映射**：载板有 4 个 DP 物理接口、无板载屏。依次插拔监控
  HPD 后确认：物理第 3 个接口对应 DPTX0（`0x508000`，block2 HPD 寄存器
  `+0x4000` 即 `0x50c000`）、PHY0（`0x514000`）和 DPU0 DC0（`0x300000`，
  DPU0 out0）；其余物理口与 DPTX1-3 的映射尚未完整验证。U-Boot 在移交
  内核前已完成 DP0 的
  1920×1080 链路训练（`DP-0 link training success`）并配置好 DC0 timing/
  CRG/DPTX/PHY。
- **BSP 初始化与双缓冲翻页（`system/libs/bsp/src/bsp_disp.c`）**：映射低
  64MiB MMIO，分配两块 1920×1080×32bpp 的 `sys_dma` framebuffer
  （pitch 7680）作为前后缓冲。初始化时把 DC0 主平面基址/步长/几何改写到
  front 缓冲：`DC0+0x1802c/0x18030`（64-bit 物理地址）、`+0x18044`
  （pitch）、`+0x1805c`（宽高）、`+0x1829c`/`+0x182a0`（plane/scale
  几何），最后写 `DC0+0x18000=1` latch。`fbdisplayd` 每帧把画面写入 back
  缓冲；`bsp_disp_present()` 通过 `DC0+0x80008` bit1（display0 vblank
  latch，W1C）轮询并清除 vblank 状态，在下一次 vblank 写基址寄存器并通过
  `0x18000=1` 提交，然后交换前后缓冲，避免扫描缓冲被改写造成撕裂。该路径
  复用 U-Boot 已训练好的 DP0 状态，尚未实现 EwokOS 自主 CRG/PLL/DPTX/PHY
  初始化、AUX/EDID 读取与链路重训。
- **用户态显示栈与 g2dd**：`system/Makefile` 编入共享 GUI 库、
  `g2dd`、`displaymand`、`fontd`、`consoled`、`load_font` 及字体/配置；
  E300 BSP 新增 `bsp_g2d.c/.h`（共享 AArch64 NEON `system/platform/
  aarch64/src/g2d_arch.c`）、`bsp_g3d.c/.h` 与 `bsp_cl.c/.h`（3D/OpenCL
  按能力声明返回 `G2D_ERR_NOT_SUPPORTED`）。`/etc/init.rd` 在
  displaymand 之前拉起 `/drivers/e300/g2dd /dev/g2d`，再拉起
  `/drivers/displaymand`、`/drivers/e300/fbdisplayd /dev/disp0`、fontd、
  load_font、consoled，并把 `session` 同时挂到 `/dev/tty0` 与
  `/dev/console0`。`fbdisplayd` 按 `libdisplayd` 接口报告 1920×1080、
  depth 32 的 `/dev/disp0`。共享画布（`libgraph`/`libdisplayd` 的 shm）
  仅在 g2dd 报告硬件 2D 版本（`g2d_get_version()!=0`）时使用
  `SHM_NOCACHE`；E300 的 g2dd 是 AArch64 NEON 软件后端（version 0），
  画布保持缓存映射，避免无缓存读写拖慢合成与贴图。
- **X 桌面**：`make -C system` 的 xwin 目标编入共享 xwin 库/应用并把
  `system/etc/xwin/init.rd` 安装为 `/etc/init.rd`、`etc/xwin/x/xinit.rd`
  安装为 `/etc/x/xinit.rd`。启动 profile 依次拉起 `g2dd`、`displaymand`、
  `fbdisplayd`、`fontd`、`load_font`、`uartd`/`sessiond`/串口会话、
  `xserverd /dev/x`、`xmouse`、`xim_none`，再由 `xsession misa` 启动
  misa WM、`statusbar` 与 `xlauncher`；`/bin/gpucube` 原由 `/etc/init.rd`
  以 root 身份在 xsession 之后拉起（见 GPU 一节）。
- **真机检查**：`ps` 可见 `/drivers/e300/g2dd`、
  `/drivers/displaymand`、`/drivers/e300/fbdisplayd`、`/drivers/fontd`、
  `/sbin/x/xwm/misa`、`/sbin/x/xmouse`、`/sbin/x/xim_none`、
  `/bin/x/statusbar`、`/bin/x/xlauncher`、`/bin/gpucube` 与串口/控制台
  `/bin/session`；`ls /dev` 可见 `g2d`、`disp0`、`x`、`displayman`、`font`。
  `devcmd /dev/g2d stat` 返回各操作计数（如 `fill`/`blit`/`blit_phy`/
  `clean`），说明桌面/窗口呈现已经通过 `/dev/g2d` 下发 2D 请求。第三
  物理 DP 口显示 xwin 桌面及窗口（包括 640×480 GPU Cube 窗口）。
- **其他 3D 入口（M1000 GPU）**：`bsp_g3d.c` 加载
  `/etc/firmware/mthreads/pgl_m1/`（25 个 BO 的 MUSA 单内核 bundle，源码
  `pgl_m1.mu` 同目录保存）：每 warp 一三角形（4×8 lane tile）处理网格/粒子，
  scissored texcol 叠加层走 256 线程块平铺 + 自适应 32 行条带拆分，clear 走
  16 字节向量化路径；支持预光照颜色、法线光照、纹理、颜色×纹理与全帧 clear。
  运行时通过 MTMMU 页表把 fb/depth/pos/attr1/tex/state 固定 GPU VA 重映射到
  客户端 shm 物理缓冲，并按内容自适应 launch grid/block。`system/libs/m1compiler`
  预编译匹配 portablegl 固定几何内核；teapot 通过 `uNormalMat` 光照
  程序在 GPU 上做顶点光照（无 GPU 时回退 CPU 光照路径）。E300 的
  `etc/xwin/x/x.json` 设置 `multi_task: 1`，避免 xserverd 合成阻塞
  `X_DCNTL_GET_EVT`。`Renderer: GPU` 真机实测（640×480，`matrix`/`Fireworks`
  为 1920×1080 全屏）：`cube` ≈760 fps、`teapot` ≈445 fps、`3ddemo` ≈750 fps、
  `matrix` ≈465 fps、`Fireworks` ≈245 fps、`imgui_demo` ≈155–170 fps。
  全屏片段着色器类 demo（ocean/grass/rainwin/colorglass/pixar/tuner/macgl/
  bricks）需要任意 GLSL→GPU 计算内核，当前没有预编译支持，因此未打包到镜像，
  避免回退 CPU。`gpucube` 与 `g2dd` 各自初始化 M1000 GPU 会互相抢占，当前
  `/etc/init.rd` 关闭了 `gpucube` 自启，把 GPU 交给 `g2dd` 的 portablegl
  卸载路径。
- **边界**：当前只驱动这一路物理第 3 口（DPTX0/DPU0），且依赖 U-Boot
  预先完成的 DP0 链路训练与 DC0 timing；其余 DP 口、独立 DP bring-up/
  热插拔重训不在本步范围。`g2dd` 当前后端仍是共享 AArch64 NEON 软件
  引擎，不是 M1000 硬件 2D/TQ 加速。

### GPU 固件、用户页表与 3D cube 作业（2026-12-22/23）

- **固件与布局**：`system/libs/bsp/src/bsp_gpu.c` 使用 `system/firmware/mthreads/mtfw-gen2_1.bin`
  原始 768 KiB（786432 字节）M1000 MCU 镜像（与 stock Ubuntu `mtgpu`
  5.2.1-M1000 使用的镜像一致，打包到 initramfs 的
  `/etc/firmware/mthreads/mtfw-gen2_1.bin`）。映射 GPU cfg 窗口
  `0x800000` 大小 `0x110000`（DAA `+0x100000`、MISC `+0x104000`），
  用 `sys_dma` 分配 0x4ba000 init_mem、MTEXT 信息页、页表页和 SLC
  dummy page，按参考驱动的 M1000 布局布置 FWIF：
  fwif `0xc0000`、FWIF 大小 `0x40ee0`、coremem `+0x28ee0`、fwcfg
  `+0x26ee0`、ccb queue `0x100ee0`、trace `0x11d030`、perf `0x14d5a8`、
  fault `0x2355c0`、util `0x23c818`、watchdog `0x23ccf8`、item pool
  `0x23d000`；FWIF 队列/跟踪指针使用固件地址基址 `0x90000000`，7 个
  CCB 队列槽步长 `0x4030`。FWIF config 配置队列基址表、ob dummy NOC
  地址、SoC timer `25000000` 与 GPU 频率 `1600000000`。
- **MMU 与启动**：MTEXT_INFO `+0x18`/`+0x30` 写入 FWIF/CCB queue 设备
  虚拟地址（基址 `0xe1c0000000`）；固件页表使用 MTMMU v4 三级格式
  （4 字节 PCE、8 字节 PDE/PTE，PTE 系统内存保护位
  `0x7c00000000000001`）；向 `0xe148` 写入页表根 PFN，按 M1000 复位序列
  配置 `0x630/0x640/0x650/0x100/0xe320/0xe328/0xe350..0xe368/0xbf8`
  后释放固件。真机握手到 `fwstatus=0x0000014d`（低字节 `0x4d`），
  `bsp_gpu_init()` 返回 0、`stage=9`。
- **CCB 提交**：在 init_mem 的 item pool 编码 `MTFW_CCB_ITEM`，请求环写入
  `0x90000000 + 0x23d000`，更新 `reqCcbCtrl.wrIdx` 后写 `0xb00` 触发
  对应队列槽；轮询响应环（条目 48 字节，`respCcbCtrl` 位于 `+0x4020`，
  消费索引 `+0x4028`）并按 `host_private_data` 匹配。`bsp_gpu_submit_nop()`
  走 GP 队列槽 0，`bsp_gpu_submit_gpu_nop()` 走 M1000 UQ 映射的队列槽 2，
  带 MTMMU 根页表与 `submission_queue_id=1`。真机输出：
  ```
  GPU init=0 stage=9 err=0 fwsize=786432
  GPU regs=0a22220a aa8a0200 00000000 00000000 daa=00000000 misc=00000001
  GPU dma fwif=... init=... core=... item=...
  GPU mtext=... pt=... fwva=90000000 mmu=00000000/...
  GPU fwstatus=0000014d bootstage=00000000
  GPU nop rc=0 respval=0 token=1000 rd=0 wr=1
  GPU gpu_nop rc=0 respval=0 token=1001 rd=0 wr=1
  ```
- **用户态页表与作业 bundle**：`system/libs/bsp/src/bsp_gpu.c` 的
  `bsp_gpu_bundle_load()` 读取 `/etc/firmware/mthreads/cube/manifest.txt`
  与 26 个 `bo_NNN.bin.gz`（原始约 38.1 MB / 压缩约 200 KB，来自 stock
  Ubuntu 上 MUSA SDK+mtgpu 运行 `cube.mu` 时捕获的 BO 快照），用
  `sys_dma` 装入并在捕获时的 GPU 虚拟地址建 MTMMU v4 三级 4 KiB 用户页表
  （PCE 4B、PDE/PTE 8B；用户 PTE 保护位 `0x3c00000000000001`，页表池
  127 页）。`bsp_gpu_bundle_submit()` 填写 `MTFW_SUBMISSION_PARA`
  （用户页表根、`page_table_generation=1`、`submission_queue_id=0`），
  在 CDM 队列槽 3 提交捕获的 CDM submission（GPU VA `0x4100606000`，
  大小 `0x1550`，CCB 命令 104）并轮询 CCB 响应。
- **GPU 3D cube 链路**：`system/bin/gpucube/cube.mu`（MUSA 内核源码）由
  MUSA `mcc` 编译为按像素光线追踪 640×480 立方体的内核，输出 ARGB
  帧缓冲；作业参数位于 BO
  `0x42e0c3c000+0x40`：输出指针 `0x107445000`、宽 `640`、高 `480`、
  旋转角 float 在 `+0x50`。`system/bin/gpucube` 加载 bundle 后置角度为 0
  先提交一帧，再在 xwin 的 `on_loop` 中按时间更新角度、重提交同一 CDM
  作业，并按 60Hz 节拍在 `on_repaint` 中用 `xwin_present_direct` 把 GPU
  输出直接写入 fps_async 交接缓冲 `ws_g2`（单次 AArch64 NEON 1:1 拷贝，
  跳过 `ws_g` 中间缓冲；`graph_blt` 仅作 direct 不可用时的回退），ESC 关闭。
  cube 内核的边线检测改为只比较命中面之外的局部坐标，避免所有像素被误乘
  0.82 暗化；光照改为面向相机的 headlight（`0.40+0.60·N·L`），六个面
  颜色明亮饱和。内核进一步做了指令级优化：使用 `__sincosf`/`__frcp_rn`、
  去掉对 slab 交点不变的光线方向归一化（省掉每像素 `sqrtf` 与除法）、展开
  三轴 slab 判定并按命中面直接计算法线与边线；stock Ubuntu MUSA 实测
  640×480 单帧 GPU 时间 0.150→0.118 ms（1.27×），1920×1080 为
  0.856→0.699 ms，角度 0.7 输出逐像素一致（diff=0）。优化后的 bundle 已
  重新捕获并替换；角度 0.7 时 EwokOS 输出与 stock Linux MUSA 运行逐位一致
  （`sum=0x4ac17a7622903`，中心 `0xff18419a`），EwokOS 连续多帧提交均
  返回 `rc=0` 且无 MMU 页错误。真机实测 `gpucube` 稳定 60 fps
  （`bsp_gpu_bundle_submit` <0.1 ms、`xwin_repaint` 约 950→82–205 µs），
  `fbdisplayd` 双缓冲翻页 59–60 fps（单帧拷贝约 1.3–1.9 ms，其余时间在
  vblank 同步处等待），窗口呈现无撕裂。`gpucube` 原由 `/etc/init.rd` 以 root 身份拉起（约 10–13 s 装入 26 个 BO / 38 MB 后显示窗口）；当前为让 `g2dd` 独占 M1000 GPU 上下文，已在 `/etc/init.rd` 注释该行，需单独使用 `gpucube` 时再手动启动；xwin 会话中的普通应用
  是 uid 100，无 `CAP_DMA`/`CAP_FRAME` 时 `SYS_DMA_ALLOC`/`SYS_MEM_MAP`
  会被拒。不要为单个应用添加全局 `/etc/cap.json`：存在该策略文件时 init
  会把整套启动 profile 切到 uid `sys`，未完整列出的驱动（如 fbdisplayd）
  会失去所需能力而无法点亮显示。
- **边界**：当前 GPU 执行的是预编译 MUSA 内核作业 bundle（等价于把 MUSA
  运行时/编译器产物固化进 RAMFS），不是 EwokOS 内的通用 MUSA 驱动/
  编译器，也没有实现 M1000 硬件 2D/TQ 或任意 GLES2 着色器的 GPU 路径；
  `bsp_cl` 仍返回不支持，`g2dd` 2D 为共享 NEON 软件后端；`bsp_g3d` 已接入
  `pgl_m1` 预编译 MUSA 三角形内核（见上文“其他 3D 入口”）。
  第三物理 DP 口上的桌面与 GPU cube 窗口已真机验证。

### 真机验证记录（2026-12-21）

- 通过启动介质（TFTP 根目录）加载 `kernel.bin` + `initramfs.img`
  （`booti` 原地运行，无搬移），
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

## Boot media and U-Boot notes (M1000 AIMODULE reference board)

Verified on 2026-12-21 with U-Boot 2025.04.

- Install `kernel.bin`, `initramfs.img`, and `m1000-aimodule.dtb` at the root
  of the U-Boot boot source. For the verified network boot path this is the
  TFTP server root; U-Boot's saved environment provides `${dtbaddr}`,
  `${kerneladdr}`, `${initrdaddr}`, `serverip`, and `ipaddr`. Configure
  `serverip`/`ipaddr` for your network.
- The board has two GMACs, but this U-Boot only instantiates `eth0`
  (`ethernet@734000`); connect the network cable to that port. The firmware
  has `tftpboot`/`bootp`/`ping` but no `pxe`, `sysboot`, `wget`, or `dhcp`.
- Boot from the U-Boot prompt:

  ```text
  tftpboot ${dtbaddr} m1000-aimodule.dtb
  tftpboot ${kerneladdr} kernel.bin
  tftpboot ${initrdaddr} initramfs.img
  booti ${kerneladdr} ${initrdaddr}:${filesize} ${dtbaddr}
  ```

- `tftpblocksize=1468` and `tftpwindowsize=1` are required for usable speed:
  default 512-byte blocks measured ~18.6 KiB/s; with these values the stock
  27 MB image loads at ~0.8–1 MiB/s.
- This U-Boot shell has no `if`, `then`, or `&&`/`||` operators;
  semicolon-separated commands continue after a failed command. The default
  `bootcmd` uses `booti` validation as its fallback gate and keeps the stock
  NVMe boot as a fallback path; do not modify the environment (`saveenv`).
- Stop autoboot during the `Press <SPACE> key to stop autoboot in 2s` window.
  U-Boot relocates the DTB near the top of 64 GiB RAM and passes its address
  to the kernel in `x0`.
- Reset through the board power/reset control; the U-Boot `reset` command can
  hang on this board.

### Fan control in EwokOS (`fand` + `bsp_fan.c`)

`/drivers/fand` registers `/dev/fan`; `bsp_fan.c` drives `pwm1 @ 0x701000`
channel 2 using **32-bit MMIO RMW only** (8/16-bit writes to this block raise
`SError` on the E300). Period is the low 16 bits of word `0x0c`
(`period = value * 10 ns`, 10000 ns at the 25 kHz lower bound from U-Boot);
duty is bits 23:16 of word `0x14` (byte offset `0x16`), inverted on the
carrier: `raw = round((100 - percent) * 256 / 100)`. Verified on real
board via `devcmd /dev/fan speed N` / `status`: period `10000 ns`,
0% -> `raw=0xff`, 30% -> `0xb3`, 100% -> `0x00`, `enabled=1`.

## References

- [MThreads MTT E300 product page](https://www.mthreads.com/product/E300)
- [MTT E300 product overview (docs, v1.6.0)](https://docs.mthreads.com/e300/version-1.6.0/e300-doc-online/product_overview/) — module spec table, M1000 SoC structure, BSP/driver architecture, open-source release model
- [NVIDIA DGX Spark README](../../nvidia/dgx.spark/README.md) — sibling pre-port notes for another unified-memory Arm AI SoC
- [SpacemiT K3 README](../../spacemit/k3/README.md) — in-repo precedent for bringing a non-GPU AI accelerator (A100 cores) into the EwokOS LLM path