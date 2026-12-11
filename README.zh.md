# ewokos.hardwares

> 语言: [English](README.md) | **中文**

EwokOS 的板级支持与各目标移植。`hardwares/` 下的每个目录都是一套自包含的
bring-up 配方，将内核 BSP 与 rootfs 构建配对，因此一个移植可以独立编译、
打包镜像并部署，无需改动共享的 `system/` 和 `kernel/` 代码树。

最活跃的硬件工作都在这里：两个 Raspberry Pi 家族（`raspi5/`、`raspix/`）
承载 VideoCore GPU 2D/3D 引擎、RP1/xHCI/DSI 设备栈、WLAN、摄像头、音频，
以及庞大的扩展板 overlay 生态；`qcom/8gen3/`（Adreno 690 GPU + Hexagon
NPU）和 `nvidia/orin.nano/`（GA10B GPU）又增加了两个真实 GPU 移植。其余
目录是 QEMU 与嵌入式板卡移植（Rockchip、Allwinner、LEGO EV3、RISC-V、
x86），完成度各不相同。

> 纯 QEMU 开发流程的推荐起点是仓库根目录的 `porting.qemu/`，而不是
> `hardwares/` 下的某个目标。快速上手见顶层 `README.md`。

## 目录结构

```text
hardwares/
├── README.md               # 英文版
├── README.zh.md            # 本文件
├── LICENSE                 # Apache-2.0
├── clockwork/
│   └── picocalc/           # ClockworkPi PicoCalc (Rockchip RK3506)
├── lego.ev3/               # LEGO Mindstorms EV3 (ARM926EJ-S)
├── miyoo/                  # Miyoo 复古掌机 (Allwinner sunxi)
├── nvidia/
│   ├── orin.nano/          # NVIDIA Jetson Orin Nano (Tegra234, GA10B GPU)
│   └── orin.nx/            # NVIDIA Jetson Orin NX 16GB on HDMI carriers (orin.nano user space)
├── orangepi/               # Orange Pi (Allwinner)
├── powkiddy/
│   └── rk3128/             # PowKiddy RK3128 板卡
├── qcom/
│   └── 8gen3/              # Radxa Dragon QCOM8GEN3 (SC8280XP, Adreno 690 GPU)
├── raspi5/                 # Raspberry Pi 5 (BCM2712, VideoCore VII)
├── raspix/                 # Raspberry Pi 1..4 / CM4 (BCM283x, VideoCore IV/VI)
├── qemu.riscv/             # QEMU RISC-V virt (rv64)
└── x86/                    # x86 / x86_64 PC 风格目标
```

板级说明（固件 `config.txt` 配方、屏幕/扩展板版本、SD 布局）按**目标**存放
在 `<target>/docs/` 下 —— 例如 `raspix/docs/`、
`raspix/3rd/clockwork/uconsole/docs/`、`orangepi/docs/` —— 而不是
`hardwares/` 根目录。

## 一个机器移植的构成

大多数移植遵循同样的双目录形态：

```text
hardwares/<target>/
├── kernel/                 # 板级支持包 + 启动胶水
│   ├── config.mk           # ARCH, ARCH_VER, SMP, PAGE_SIZE, LOAD_ADDRESS, QEMU_MACHINE
│   ├── Makefile            # 构建内核镜像，在 QEMU 中运行/调试（支持的目标）
│   ├── bsp/                # SoC 初始化、MMU/IRQ/定时器、内存映射白名单、启动入口
│   └── *.lds.S / *.dts     # 链接脚本 / 设备树（按平台）
├── system/                 # rootfs 构建
│   ├── make.inc            # HW, ARCH, ARCH_VER, BSP_LFLAGS（链接契约）, PGL_G3D（GPU 开关）
│   ├── Makefile            # basic / network / gui / x / sd 目标
│   ├── libs/               # arch_<soc> + GPU 库（videocore / adreno / ga10b）+ bsp 静态库
│   ├── drivers/            # 机器专属用户态守护进程
│   ├── etc/                # init.rd 配置（basic/gui/network/xwin）、display.json ...
│   └── apps/               # 板卡专属应用
└── 3rd/                    # 板卡 overlay 与第三方设备集成（仅 Pi）
```

关键构建变量（见 `kernel/config.mk` 与 `system/make.inc`）：

| 变量 | 含义 |
|------|------|
| `ARCH` | `arm`、`aarch64`、`rv64`/`riscv`、`x86` |
| `ARCH_VER` | `v5`、`v7`、`v8`、`x64` —— 选择架构代码路径 |
| `HW` | 板卡名；产物落在 `system/build_<ARCH>/<HW>/` |
| `SMP` | `yes`/`no` —— 多处理器支持 |
| `PAGE_SIZE` | `4k` / `16k` / `64k`（内核 MMU 页大小） |
| `LOAD_ADDRESS` | 固件/bootloader 跳转的物理入口地址 |
| `BSP_LFLAGS` | BSP 栈的链接顺序，如 `-lbsp -lvideocore -larch_bcm2712` |

rootfs 按层组装 —— `basic` → `network` → `gui` → `x` —— `sd` 目标把
`system/build_<ARCH>/<HW>/rootfs/` 打包成 ext2/ext3 镜像。

## 平台支持矩阵

支持情况反映本代码树中已提交的源码与构建配方；各板卡的硬件验证深度不一。

| 目标 | 板卡 / SoC | ARCH | GPU / 2D 加速 | SMP | 运行环境 | 状态 |
|------|-----------|------|---------------|-----|----------|------|
| `raspi5/` | Raspberry Pi 5 · BCM2712 (Cortex-A76) + RP1 | `aarch64` v8 | **VideoCore VII** (V3D 7.1, 12 QPU) | yes | 真实硬件（上游 QEMU 无机型模型） | 活跃，硬件栈最完整 |
| `raspix/` | Raspberry Pi 1..4 / CM4 · BCM283x | `arm` v7 + `aarch64` v8 | **VideoCore IV** (V3D 2.1) + **VideoCore VI** (V3D 4.2) | yes | QEMU (`raspi2b`/`raspi3b`) + 真实硬件 | 强健，扩展板生态最广 |
| `raspix/3rd/clockwork/uconsole/` | ClockworkPi uConsole · Raspberry Pi CM4 (BCM2711) | `aarch64` v8 | VideoCore VI（继承 `raspix`） | yes | 真实硬件 | `raspix` 的 overlay |
| `qcom/8gen3/` | Radxa Dragon QCOM8GEN3 · Qualcomm SC8280XP (8cx Gen3) | `aarch64` v8 | **Adreno 690** (a6xx) 2D/3D + 计算；Hexagon NPU | yes | 真实硬件（UEFI + PXE 启动，NVMe rootfs） | 活跃硬件移植 |
| `nvidia/orin.nano/` | NVIDIA Jetson Orin Nano · Tegra234 | `aarch64` v8 | **GA10B** (Ampere, sm_87) 计算 + 3D；VIC 2D | yes | 真实硬件（UEFI loader） | bring-up 移植，GPU 已上板验证 |
| `nvidia/orin.nx/` | NVIDIA Jetson Orin NX 16GB · Tegra234 | `aarch64` v8 | **GA10B**（沿用 `orin.nano`） | yes | 真实硬件（UEFI loader，HDMI） | GPU 与 LLM 已上板验证 |
| `clockwork/picocalc/` | ClockworkPi PicoCalc · Rockchip RK3506 | `arm` v7 | 无（framebuffer） | yes | QEMU (`raspi2b`) + 真实硬件 | 专用板卡移植 |
| `powkiddy/rk3128/` | Rockchip RK3128 板卡 | `arm` v7 | 无（framebuffer） | yes | QEMU (`raspi2b`) + 真实硬件 | 在树移植 |
| `miyoo/` | Miyoo 掌机 · Allwinner sunxi | `arm` v7 (Cortex-A7) | 无（framebuffer） | yes | 真实硬件 | 活跃掌机移植 |
| `orangepi/` | Orange Pi · Allwinner | `arm` v7 | 无（framebuffer） | no | QEMU (`raspi2b`) + 真实硬件 | 在树移植 |
| `lego.ev3/` | LEGO Mindstorms EV3 · ARM926EJ-S | `arm` v5 | 无（framebuffer） | no | QEMU (`versatilepb`) + 真实硬件 | 在树移植 |
| `qemu.riscv/` | QEMU RISC-V `virt` | `rv64` | 无 | yes（4 核） | QEMU（MTTCG） | 活跃 SMP 桌面移植 |
| `x86/` | x86 / x86_64 PC | `x86` (`x64`) | 无（VBE/framebuffer） | yes（4 核） | QEMU (`pc`) | 机器本地内核 + 系统 |

Raspberry Pi 家族使用 VideoCore，`qcom/8gen3` 驱动 Adreno 690，
`nvidia/orin.nano` 驱动 GA10B（外加 VIC 2D 引擎）；Rockchip、Allwinner、
EV3、RISC-V 和 x86 移植驱动普通 framebuffer，走软件/NEON/SSE 的
`bsp_g2d` 路径。

---

## 各平台说明

### `raspi5/` — Raspberry Pi 5 (BCM2712)

- **配置**：`ARCH=aarch64`、`ARCH_VER=v8`、`SMP=yes`、`PAGE_SIZE=16k`、
  `LOAD_ADDRESS=0x80000`（固件加载 `kernel8.img`）。上游 QEMU 没有
  `raspi5` 机型模型，因此本移植面向**真实硬件**。
- **SoC**：BCM2712（四核 Cortex-A76），**RP1** 南桥经 PCIe 连接
  （Gen2，inbound 窗口偏移 `0x1000000000`）—— USB、GPIO 以及 DSI/DPI
  显示管线全部挂在 RP1 上。
- **libs**：`arch_bcm2712` + `videocore` + `bsp`（链接顺序很重要 ——
  `BSP_LFLAGS = -lbsp -lvideocore -larch_bcm2712`）。
  - `arch_bcm2712`：VPU property **mailbox**、`xhci`/DWC3 USB 3、`rp1` +
    `rp1_dsi` + `rp1_dpi`（显示）、`mmc`/`sdhci`（SD，启动后切换
    50 MHz 高速）、`nvme`、
    `framebuffer`、`native_hdmi`（HDMI/CVT-RB 时序）、`gpio`、`i2c`、
    `spi`、`pl011_uart`。
  - `videocore`：**VideoCore VII** V3D 7.1 2D 引擎（见 VideoCore 章节）。
- **drivers**：`cpud`（温度/调频）、`fand`（风扇）、`uartd`、`wlan`
  （Broadcom SDIO）、`fbdisplayd` / `dsi_fbdisplayd`、`nvmefsd`
  （NVMe 根文件系统）。
- **3rd/**：`waveshare.pi` LCD 扩展板、`sunfounder`、`xpt2046d` 电阻触摸、
  `4inch-HDMI-Display-C`、`shchv`。
- **部署**：用户态二进制从 `system/build_aarch64/rootfs/drivers/raspi5/`
  拷贝到板上；`make sd` 打包 512 MB ext2/ext3 镜像（若大型项目资产被暂存
  进 rootfs，注意镜像体积）。

### `raspix/` — Raspberry Pi 家族 (BCM283x: Pi 1/2/3/4, CM4)

- **配置**：一棵树双架构 —— `arm` v7（`LOAD_ADDRESS=0x8000`，QEMU
  `raspi2b`）与 `aarch64` v8（`LOAD_ADDRESS=0x80000`，QEMU `raspi3b`）；
  `SMP=yes`、`PAGE_SIZE=4k`（Pi 1..4 不支持 16k 页）。
- **libs**：`arch_bcm283x` + `videocore` + `bsp`
  （`BSP_LFLAGS = -lbsp -lvideocore -larch_bcm283x`）。
  - `arch_bcm283x`：VPU property **mailbox**、`dwc2`（USB）、`sdhost`
    （SD）、`i2c_bsc`、`pl011_uart`、`dsi1`（DSI 屏）、`framebuffer`、
    `mbox_actled`。
  - `videocore`：**双 GPU 路径** —— VideoCore IV（V3D 2.1，Pi 3）走 SRQ
    启动器，VideoCore VI（V3D 4.2，Pi 4/CM4）走 CSD；初始化时探测 SoC
    并分发匹配的 kernel。
- **drivers**：`cpud`、`uartd`、`soundd`、`camd`（Unicam 摄像头）、`btd`
  （蓝牙）、`wlan`、`g2dd`、`hid_joystickd`、`fbdisplayd`、`dsi_fbdisplayd`。
- **3rd/**：最大的 overlay 集合 —— `waveshare.pi`（多种 LCD/触摸扩展板）、
  `clockwork/uconsole`（CM4 上的 ClockworkPi uConsole / DevTerm）、
  `banli`、`gnpe`、`xgo.pi`（机器狗）、`unified`、`others`。
- **docs/**：`board revisions`、`raspi_config.txt`（按屏幕/扩展板的固件
  `config.txt` 配方）。

### `raspix/3rd/clockwork/uconsole/` — ClockworkPi uConsole (CM4)

- 不是独立内核：它是 **`raspix` 的 overlay**（`HW=raspix`、
  `ARCH=aarch64`、`BSP_LFLAGS = -lbsp -larch_bcm283x`），因此继承
  BCM2711 VideoCore VI 路径。它有自己的 `make.inc`，构建产物落在
  `raspix/3rd/clockwork/uconsole/build/drivers/clockwork/`（`MF=clockwork`）。
- 增加 uConsole 专属 **drivers**：`soundpwmd`（PWM 音频）、`dsi`、
  `fbdisplayd` / `fbdisplay6d`（DSI 屏）、`powerd`（电源/电池）。
- `etc/` 附带固件 `config.txt` overlay：`clockworkpi-uconsole`（Pi 4）
  与 `clockworkpi-uconsole-cm5`（Pi 5），含 `vc4-kms-v3d` 及 PCIe/UART 参数。

### `qcom/8gen3/` — Radxa Dragon QCOM8GEN3 (Qualcomm SC8280XP)

- **配置**：`ARCH=aarch64` v8、`HW=8gen3`；通过板载 EDK2 **UEFI** 固件
  启动（无 U-Boot），也支持 PXE 启动；rootfs 在 NVMe（ext3）上。QEMU
  没有 sc8280xp 模型 —— 存在一个 `TEST_QEMU=1` 的 virt 冒烟测试变体，
  仅用于内核 bring-up。
- **libs**：`adreno`（Adreno 690 a6xx bring-up：从 `/firmware` 加载高通
  签名的 zap/GMU/SQE 固件、RPMh 电源域、CP ring）、`adrenocompiler`
  （mesa freedreno/**ir3** GLSL→NIR→ir3 shader 编译器）、`adrenonpu`
  （Hexagon HTP NPU）、`kuda`（CUDA 兼容计算 BSP，驱动量化 LLM 推理）、
  `bsp`。
- **GPU**：2D 走 `adreno_2d`；GLES2/EGL offload、Vulkan 与 OpenCL/KUDA
  计算跑在真实 GPU 上。构建开关为 `system/make.inc` 中的 `PGL_G3D=yes`；
  运行时开关为 `ADRENO_ENABLE=1` 加上 `adreno_3d_init` 成功。
- **drivers**：`fbdisplayd`、`wlan`（WCN6855）、`powerd`（TW220 PMIC）、
  `fand`、`pcied`、`uartd`，以及 NVMe/SD 探测/安装辅助工具。
- **docs/**：Wi-Fi/蓝牙/Type-C bring-up 笔记、NPU 结果、KUDA 测试流程
  与 LLM 优化报告。

### `nvidia/orin.nano/` — NVIDIA Jetson Orin Nano (Tegra234)

- **配置**：`ARCH=aarch64` v8、`HW=orin.nano`、`SMP=yes`（6 个 A78AE
  核）；通过 UEFI loader 启动；ramfs 救援 shell 与以太网用于 bring-up。
- **libs**：`ga10b`（GA10B Ampere GPU：完整的用户态**安全启动链** ——
  BPMP → ACR-GSP → PMU RTOS → FECS/GPCCS → golden context —— 然后是
  CE blit 与 QMD 计算提交）、`nvcompiler`（手写纯 C 的
  **NIR → sm_87 SASS** shader 编译器，与 nvcc 13.5 逐位比对验证）、`bsp`。
- **GPU**：计算（真实 nvcc cubin）与 3D GLES offload 已上板验证；独立的
  **VIC** 引擎负责 2D（fill/blit/scale/rotate），已集成进 xwin 桌面。
  构建开关 `PGL_G3D=yes`。
- **drivers**：`ga10bd`、`gpud`、`fbdisplayd`、`fand`、`gpiod`、`i2cd`、
  `pcied`、`uartd`、`net`，以及探测/诊断工具（`vicprobe`、`dceprobe`、
  `bpmpdiag`、`g3dtest`、`orinmon`）。
- **docs/**：`ga10b-3d-handover.md`、`nvcompiler-handover.md`、
  `vic-2d-handover.md`、`display-4k-handover.md` —— 整个 bring-up 的
  寄存器级证据。

### `nvidia/orin.nx/` — NVIDIA Jetson Orin NX 16GB (Tegra234)

- **配置**：`ARCH=aarch64` v8、`SMP=yes`（8 个 A78AE 核，cluster1 与
  cluster2）；系统以 `HW=orin.nano` 构建，用户态、GPU 库和 projects 都沿用
  orin.nano。
- **自有部分**：内核 MPIDR 表；loader 接管 UEFI 已在驱动的 HDMI 扫描输出，
  并可从 NVMe extent 读取大于 ESP 的启动 ramfs；配套的 `libs/bsp` 和
  `fbdisplayd`。详见该目录 README。

### `clockwork/picocalc/` — ClockworkPi PicoCalc (Rockchip RK3506)

- **配置**：`ARCH=arm` v7、`BSP=rk3506`、`SMP=yes`，bring-up 用 QEMU
  `raspi2b`。
- **libs**：`arch_rk3506`（DesignWare `dwmmc`、`gpio`、`i2c`、`spi`、
  `framebuffer`、Rockchip `pinctrl`）+ `bsp`。无 VideoCore。

### `powkiddy/rk3128/` — Rockchip RK3128

- **配置**：`ARCH=arm` v7、`BSP=rk3128`、`SMP=yes`，QEMU `raspi2b`。
- **libs**：`arch_rk3128`（`dwmmc`、`framebuffer`、`sd`）+ `bsp`（软件
  `g2d`/`g3d`/`cl` 派发层）。无 VideoCore。

### `miyoo/` — Miyoo 掌机 (Allwinner sunxi)

- **配置**：`ARCH=arm` v7（`CPU=cortex-a7`）、`SMP=yes`。
- **libs**：`arch_miyoo`（`framebuffer`、sunxi `sdmmc`/`sd`）+ `bsp`。
  无 VideoCore；掌机专属的音频/图形/存储配置。

### `orangepi/` — Orange Pi (Allwinner)

- **配置**：`ARCH=arm` v7、`SMP=no`，QEMU `raspi2b`。
- **libs**：`arch_orangepi`（最小化 `sd`）+ `bsp`。内核/系统/板卡打包
  齐备；该移植刻意保持精简。

### `lego.ev3/` — LEGO Mindstorms EV3

- **配置**：`ARCH=arm`、`CPU=arm926ej-s`、`ARCH_VER=v5`（ARMv5）、
  `BSP=ev3`，QEMU `versatilepb`。
- **libs**：`arch_ev3`（`gpio`、`sdmmc`、`spi`、`uart`、`framebuffer`）
  + `bsp`。无 SMP、无 VideoCore；含 EV3 专属驱动与打包。

### `qemu.riscv/` — QEMU RISC-V virt

- **配置**：`ARCH=rv64`、`-march=rv64g_zifencei`、`SMP=yes`（4 核）、
  `DEBUG=no`（-O2）；QEMU `virt` 以 MTTCG 运行（`-accel tcg,thread=multi`、
  `-cpu rv64,zihintpause=true`，内核自旋锁依赖 pause 提示），在
  `0xe0000000` 加载 `root_riscv.img`。
- **libs**：`arch_virt`（`sd`、`virtio`、`framebuffer`、`fw_cfg`、`dma`）+
  `bsp`。驱动：`fbdisplayd`（经 fw_cfg 的 ramfb 扫描输出）、`keybd`/`moused`
  （virtio-input）。base、GUI、X 流程齐备；网络集成比 `porting.qemu` 轻量。

### `x86/` — x86 / x86_64 PC

- **配置**：`ARCH=x86`、`ARCH_VER=x64`，QEMU `pc`、`SMP=yes`
  （`QEMU_SMP_CORES ?= 4`）、`LOAD_ADDRESS=0x00100000`。
- **libs**：仅 `bsp` —— x86 架构代码在共享内核平台层。完整的机器本地
  内核与系统配方，含 GUI/X 栈。

---

## VideoCore（Raspberry Pi GPU + VPU 固件）

这是本代码树中最深入、也最 Pi 专属的部分，而 "VideoCore" 一词涵盖
**两个不同的东西**，都存在于 Pi 移植中：

1. **VideoCore VPU 固件 mailbox** —— ARM 核与 SoC 固件通信的
   property/寄存器接口（分配 framebuffer、查询显示、设置时钟与电源域）。
   实现在 `libarch_bcm2712`（raspi5）与 `libarch_bcm283x`（raspix）。
2. **VideoCore GPU（V3D QPU 阵列）** —— 作为计算引擎直接编程，加速
   离线 ARGB8888 2D 绘制（fill、blit、alpha 混合、旋转、缩放、拷贝）。
   实现在 `libvideocore`。

### 1. VPU 固件 Mailbox（`libarch_bcm2712` / `libarch_bcm283x`）

ARM 侧与 VideoCore VPU 通过硬件 mailbox 交换消息（BCM2712 上位于外设
偏移 `0x13880`；BCM283x 上是标准 mailbox 窗口）。使用两个通道：

| 通道 | 值 | 用途 |
|------|----|------|
| `PROPERTY_CHANNEL` | 8 | 结构化 property tag（读/写 SoC 与显示状态） |
| `FRAMEBUFFER_CHANNEL` | 1 | 传统 framebuffer 分配 |

缓冲区地址会与 **VC 总线别名**做 OR，让固件看到正确的内存属性：

| 别名 | 值 | 含义 |
|------|----|------|
| `MAILBOX_VC_ALIAS_NONCACHED` | `0x40000000` | 非缓存访问 |
| `MAILBOX_VC_ALIAS_COHERENT` | `0xC0000000` | 缓存一致访问 |

在用的 property tag 包括 framebuffer/显示控制（`ALLOCATE_BUFFER`
`0x40001`、读/写物理与虚拟宽高、色深、像素序、pitch、虚拟偏移、
`GET_EDID_BLOCK`、`GET_NUM_DISPLAYS`）与时钟控制（`GET_CLOCK_RATE`
`0x30002`、`GET_MAX_CLOCK_RATE` `0x30004`、`SET_CLOCK_RATE`
`0x38002`）。消费方：

- **`framebuffer.c`** 分配扫描输出缓冲并查询屏幕/HDMI 几何（结构化 tag
  块，镜像 Circle 的 `bcmpropertytags.h`）。
- **`v3d_g2d.c`** 在初始化时把 **V3D 时钟**（`FW_CLOCK_V3D = 5`）钉到
  最大值并读回实际频率，经 `bsp_g2d_clock_hz()` / `g2d` 的 `GET_CLOCK`
  设备控制上报。

`bcm2712_mailbox_call_timeout()` 是非阻塞入口：超时即返回而不是永远
自旋，避免永不答应的固件挂死调用方守护进程。

### 2. VideoCore GPU 2D 引擎（`libvideocore`）

EwokOS 不走固件的渲染栈，而是把 **V3D QPU 阵列直接**当作通用计算设备
编程（CSD / SRQ 提交），运行手写 QPU kernel，对调用方的 ARGB8888 缓冲
**原地**操作（零拷贝）。支持三代 VideoCore：

| SoC | 机器 | VideoCore | V3D | QPU 数 | 提交路径 | bring-up 要点 |
|-----|------|-----------|-----|--------|----------|---------------|
| BCM2712 | `raspi5` (Pi 5) | **VII** | 7.1 | 12（固定） | CSD | `hub "VHUB"` + `core0` + SMS 上电；寄存器经 `SYS_MEM_MAP_NOCACHE` 映射（V3D 在主 MMIO 窗口之外；根守护进程的 CAP_FRAME 能力覆盖它） |
| BCM2711 | `raspix` (Pi 4 / CM4) | **VI** | 4.2 | 探测 | CSD | 恒等映射外设窗口；V3D 位于停摆的 AXI 异步桥之后，只有 PM/ASB 寄存器序列能打开 |
| BCM2837 | `raspix` (Pi 3) | **IV** | 2.1 | ≤ 16（每 QPU 1 线程） | SRQ | 无可用 CSD —— kernel 经 SRQ 用户程序启动器运行（GPU_FFT 协议）；经固件 GRAFX 域调用上电 |

初始化时识别 SoC（`v3d_g2d_ver()` 返回 `21` / `42` / …，QPU 数经
`g2d_count_qpus()` 探测），每次分发选择匹配的 kernel 集与提交路径。

#### g2d 三层架构

VideoCore 代码隔离在自己的静态库 `libvideocore.a` 中，分三层
（raspi5 与 raspix 形态相同）：

```text
graph lib / xserverd compositor
        │  g2dclient (IPC)
        ▼
g2dd daemon           system/gui/drivers/g2dd/g2dd.c   (无状态 /dev/g2d 字符设备,
        │                                              shm/dma 画布 attach + 缓存)
        │  bsp_g2d_*()
        ▼
libbsp  bsp_g2d.c     hardwares/<hw>/system/libs/bsp/src/g2d/bsp_g2d.c
        │             公开 bsp_g2d API、参数校验、矩形裁剪、
        │             标量 CPU + 架构 NEON/SSE 路径, #include <videocore/vc_g2d.h>
        │  gpu_*_op() / gpu_*_surface()
        ▼
libvideocore vc_g2d.c Q15 仿射映射数学、GPU 资格门、
        │             大表面分带/分块策略、QPU 分发
        │  v3d_g2d_*()
        ▼
libvideocore v3d_g2d.c 硬件 bring-up（映射寄存器、探测 IDENT、电源/时钟、
        │              SMS/ASB、L2 缓存）、缓存一致性、CSD/SRQ 提交
        │  mailbox property 调用 + MMIO 寄存器写
        ▼
VideoCore VPU 固件 + V3D QPU 阵列（GPU）
```

- **公开头文件**：只导出 `include/videocore/vc_g2d.h`；`v3d_g2d.h` 与
  生成的 kernel 头文件保持库内私有。
- **`g2d_map_t`** 是 Q15 定点仿射系数集，与 kernel uniform 布局逐字
  共享：`u = (pu*X + qu*Y)>>15 + cu`、`v = (pv*X + qv*Y)>>15 + cv`。
  `g2d_map_params()` 构建 crop→rect 映射（含 0/90/180/270 旋转），
  `g2d_map_rotate()` 构建任意角度整表面旋转映射，`g2d_rotated_size()`
  返回任意角度的包围盒。

#### QPU kernel

所有 kernel 均为 ARGB8888，同时在全部 QPU 上运行（lane 0..15 = 一个
16 像素组，`qid` 选择行带），越界 lane 重定向到 scratch 汇聚点，因此
任意宽高都安全。

- **raspi5（V3D 7.1，CSD）** —— 8 个 kernel，预生成于
  `g2d_qpu_kernels.h`：`argb_fill`、`argb_fill4`（vec4）、`argb_blit`、
  `argb_alpha`、`argb_rotate`、`argb_rot90`（直角专用，源连续读）、
  `argb_scale_pow2`（对齐的 2 的幂缩小）、`argb_copy`（1:1 vec4）。
- **raspix** —— 两套生成集：
  - **V3D 4.2（CSD）**用于 Pi 4：`argb_fill`、`argb_blit`、`argb_rotate`、
    `argb_alpha`、`argb_rot90`（在 `g2d_qpu_kernels*.h`）。
  - **VC4 / V3D 2.1（SRQ）**用于 Pi 3：`argb_*_vc4` 加 `_loop` / `_gather`
    变体 —— VC4 没有 TMU store，每组都经 VPM 写出并由 VDW DMA 出去
    （GPU_FFT store 协议）。

raspix 树还附带 **QPU 汇编工具链**，位于 `videocore/src/tools/`
（`qpuasm.py` —— VC4/V3D 4.2 汇编器/反汇编器、`gen_kernels.py`、
`gen_vc4_loop.py`），指令流可就地重新生成；raspi5 的 kernel 以预生成
形式提交。

#### 值得了解的执行机制

- **零拷贝、无 V3D MMU**：kernel 通过**物理**地址读写调用方缓冲。由于
  QPU 没有 MMU，每个调用方提供的 `*_phy` 都必须通过 RAM 范围校验门
  （`v3d_g2d_phy_valid`），覆盖可分配范围、`sys_dma` 窗口与
  `IPC_CONTIG` shm slab。
- **资格门**（`gpu_phys`、`gpu_ok`、`gpu_map_fits`、`gpu_clip_rect`）：
  缓冲必须物理连续（contig shm slab 或 `sys_dma`）、带有已解析的物理
  基址，且落在 32 位 TMU 地址空间内（< 4 GB）。映射系数必须装得进
  kernel 的有符号 24×24 乘法。
- **`libvideocore` 内部无 CPU 回退**：不合格或失败的分发只报告失败；
  由 `bsp_g2d.c` 决定是否走其标量/NEON CPU 路径。**超时的分发绝不
  重放**（它可能仍占有或已部分写入目标）。raspix 上是三态结果
  （`GPU_DONE` / `GPU_UNSUPPORTED` / `GPU_FAILED`），把"不归我管"与
  "尝试过但失败"区分开；raspi5 以非零表示成功。
- **预加载 kernel**：指令流在初始化时一次性暂存进物理连续的
  `dma_alloc` 内存；每次分发只刷新小小的 uniform 块。
- **缓存一致性**：独立分发用 PRE（丢弃过期 V3D L2/slice 行、clean ARM
  源）与 POST（排空 TMU 写合并器、clean L2 到 DRAM、invalidate ARM
  目标）把自己括起来。`NOCACHE` dma 画布跳过这一步。分带/分块的大表面
  操作共享一对括号（首带 PRE、末带 POST），中间有每带的 uniform 可见性
  屏障。
- **大表面分批（raspi5）**：超过 `G2D_BIG_SURFACE`（4 MB —— 实测的 L2
  遍历顺序悬崖）的目标被切成 512 KB 水平**带**（blit/copy/alpha/scale）
  或 256×256 **块**（rotate，其遍历对角穿越源），让每次分发的足迹保持
  在缓存量级。
- **vec4 快路径（raspi5）**：`argb_copy` / `argb_fill4` 每 lane 每次 TMU
  请求搬 16 字节，由一次性硬件探测（`v3d_g2d_vec4_ok`）把关，硅片拒绝
  时把快 kernel 停泊。

#### 构建与链接

- `libs/Makefile` 强制顺序 `arch_bcm2712|arch_bcm283x → videocore →
  bsp`：`videocore` 与 `bsp` 引用 arch 库安装进 SDK include 目录的头
  文件，`bsp_g2d` 还额外引用 `videocore/vc_g2d.h`。
- `libvideocore.a` 安装到 `system/build_<ARCH>/<HW>/lib`，`vc_g2d.h`
  安装到 SDK include 目录。
- 最终链接使用 `make.inc` 的 `BSP_LFLAGS`；顺序
  `-lbsp -lvideocore -larch_bcm<soc>` 很重要，因为 `bsp_g2d` 调用
  `videocore`，后者又调用 `arch_bcm<soc>` 的 mailbox 辅助函数。

#### raspi5 与 raspix 速览

| 方面 | `raspi5` (BCM2712 / VC7) | `raspix` (BCM283x / VC4+VC6) |
|------|--------------------------|------------------------------|
| V3D 版本 | 仅 7.1 | 2.1（Pi 3）**与** 4.2（Pi 4），初始化时选择 |
| 寄存器访问 | `SYS_MEM_MAP_NOCACHE` 窗口（主 MMIO 之外） | 恒等映射外设窗口 |
| 上电/提交 | SMS 上电 + hub AXI 启动，CSD | Pi 4 CSD 走 AXI 异步桥（PM/ASB）；Pi 3 走固件 GRAFX + SRQ |
| 分发 API | `gpu_*_op()` 包装层负责分带/分块 + kernel 选择；`gpu_*_surface()` = 单矩形 | `gpu_fill` / `gpu_rot90_surface` 内部经 `v3d_g2d_ver()` 做版本分发 |
| 结果模型 | 非零 = 成功 | 三态 `GPU_DONE` / `GPU_UNSUPPORTED` / `GPU_FAILED` |
| QPU 汇编器 | kernel 预生成 | `src/tools/`（qpuasm.py + 生成器）在树内 |

### 3. 3D offload（GLES / Vulkan）

2D 之外，两个 Pi 移植都为 GLES2/EGL 栈（`projects/opengl`）携带
**设备上 shader 编译器**：`raspi5/system/libs/v3dcompiler`（mesa
Broadcom 后端，GLSL ES 3.10 → NIR → VIR → **V3D 7.1** QPU）与
`raspix/system/libs/v3dcompiler`（同一后端为 **V3D 4.2** 构建，
Pi 4/CM4）。GPU 路径由各机器 `system/make.inc` 的 `PGL_G3D=yes`
把关；共享的 `raspix` 镜像在初始化时查询实际 V3D 版本，在不支持的
硅片上退回 CPU/NEON 光栅化器（Pi 3 的 V3D 2.1 没有 CSD 计算；Pi 5
板卡使用 `raspi5` 镜像）。同一编译器契约也服务于 Vulkan GPU 设备。
完整 GPU 故事（含 Adreno 与 GA10B）见顶层 README 与 wiki 第 27 章。

---

## 构建一个机器移植

通用流程（支持 QEMU 的目标还可以在内核目录 `make run` / `make debug`）：

```bash
# 1. 构建根文件系统（暂存到 system/build_<ARCH>/<HW>/rootfs）
cd hardwares/<target>/system
make x          # basic -> network -> gui -> x （或：make basic / network / gui）

# 2. 打包 SD/eMMC 镜像（默认 ext3；支持 FS=ext2）
make sd

# 3. 构建内核镜像
cd ../kernel
make            # QEMU 目标：make run / make debug / make gdb
```

真实硬件 Pi 目标（`raspi5`，以及跑在硅片上的 `raspix`）跳过 QEMU：把
内核镜像与暂存的 rootfs（或 `sd` 镜像）拷贝到启动分区 / SD 卡，再套用
匹配的固件 `config.txt` overlay（见 `raspix/docs/raspi_config.txt` 与
`3rd/` overlay 树）。

## 备注

- `<target>/system/drivers/` 下的板卡专属 Makefile 由移植维护者负责；
  驱动目录缺少 Makefile 时就不会接入构建。
- 若这里引用的目录在本地缺失，你的 checkout 中 `hardwares/` 树可能是
  子模块 —— 构建前先初始化子模块。
- `3rd/` overlay 树（仅 Pi）集成 Waveshare/SunFounder LCD+触摸扩展板、
  ClockworkPi uConsole/DevTerm 屏幕+电源栈及其他扩展件；每个都自带
  显示配置与驱动胶水。