# Apple M4 MacBook Pro（14 英寸，Mac16,1 / J604AP / T8132）EwokOS 移植

> 语言: [English](README.md) | **中文**

本目录是 EwokOS 在 Apple M4 MacBook Pro（14 英寸，2024，`Mac16,1` / `J604AP` / `T8132`）上的板级移植，是 `hardwares/apple/m4` SoC 家族共享树（与 Mac mini 共用内核、EFI 启动器及一致的驱动/库）下的 MacBook Pro SKU。

## 状态

初始板级移植、直接 m1n1 启动链、rootfs/ESP 部署与显示回退修复均已完成；目标机可启动进入 EwokOS。当前内建屏通过接管 iBoot 留下的运行态 DCP 会话进入内建面板路径（3024×1964@120Hz，74 行刘海可见区偏移）；DCP 不可用时回退 U-Boot/iBoot 固件 framebuffer（支持 GOP 像素格式转换与 28 MiB framebuffer 映射）；内建键盘与触控板通过 `mtphid`（DockChannel MTP + AppleHIDTransport FIFO）接入 HID 输入栈，已支持键盘 descriptor Report ID 解析、Force Touch actuator device-controlled 模式/强度/波形、touchpad 尺寸与工具分辨率查询、Linux magicmouse-mtp 状态化手掌过滤、物理左右中键、HID 映射与两指水平/垂直滚动、三指中键手势，以及实体点击抖动抑制、快速点击与键盘长按阈值修正；已同步 Mac mini 基线的 AGX/G2D/G3D/NVMe 优化。J604 内建面板 DCP（含 74 行刘海可见区偏移、PMGR/PS_PROT/PMC 维持与软件调光持久化）、外接 USB-C DP/HDMI 拓扑（含 AOP GPIO41 HDMI HPD、DCP RTKit 残留消息容错、外部显示 sleep/wake 与外接 DP 音频 OSSerialize 元素协商）、六功放音频（含 AP GPIO15 SDZ、每功放 TDM slot 映射、ADT `amp-tx-zd-config` SDOUT 空闲槽配置、DP 音频休眠停止/唤醒重开）、双 SPMI USB-PD（含 MagSafe 3 hpm5 初始化/探测）、三路 USB-C 主机控制器、SMC 电池状态与 J604 93 路电源轨、键盘背光 PWM、GL9755 SD 读卡器（含 SDHCI 分频修正、4-bit/high-speed、UHS SDR50/SDR104 1.8V、CMD19 调谐/周期重调谐、dart-apcie2 SDMA/PIO 回退与失败重试）已按设备树补入代码；SMC 电池/AC 插拔状态（`ac=1→0→1`、满电 `BSFC=1 charging=0`）、MagSafe 3 供电合约、合盖/开盖与电源键短按的 display sleep/wake 扇出，以及 `devcmd /dev/power0 shutdown` 和电源键长按 3 秒快速关机（SMC `MBSE=offw/off1` + SPMI PMU `boot_stage=0`/`shutdown_flag bit3`）已实机验证；内建面板睡眠采用 `xserverd` 黑帧加键盘背光/触控板等外设休眠扇出，保留运行态 DCP 会话而不调用会令 J604 固件崩溃的 `IBOOT_SET_POWER(false)`。硬件级系统深睡/唤醒、硬件面板背光、SD 电源复位时序实机验证、可选 HPAI 内部麦克风采集（`/tmp/m4soundd.caproute=intmic`，含屏幕隐私指示点）已接入但待上机验证，相机/ISP、Touch ID 等仍待后续。

## 目标机参数

| 项目 | 参数 |
|---|---|
| 机型标识 | `Mac16,1`，板卡标识 `J604AP` / `target-type = J604`，`board-id = 0x22`，ADT compatible `apple,j604` |
| SoC | Apple M4（T8132），10 核：4 性能核 + 6 能效核 |
| 内存 | 16 GiB 基线构建（更大内存配置需调整内核常量） |
| 存储 | 内置 NVMe（Apple ANS2），500.3 GB 级，4Kn（4096 B 逻辑块） |
| 显示 | 14.2" Liquid Retina XDR（3024×1964）+ HDMI + Thunderbolt DP；内建面板 DCP 3024×1964@120Hz 可用（74 行刘海偏移），失败时回退固件 framebuffer；外接 DP/HDMI 拓扑已接入 |
| 无线 | Wi-Fi 6E + BT 5.3，BCM4388C2 `guam` 模块；Wi-Fi 使用 `guam` 固件，蓝牙支持 `guam-a`/`guam-u` 双模块回退 |
| 接口 | 3× Thunderbolt 4（USB-C）、MagSafe 3、HDMI、3.5 mm、SDXC；无内置以太网 |
| 输入 | 内建背光键盘、Force Touch 触控板；`mtphid` 经 DockChannel MTP 接入 HID 输入栈，键盘与触控板已实机验证 |
| 固件 | Apple iBoot + ADT；第三系统经 APFS 启动 stub + m1n1/U-Boot EFI 链加载 |

## 文档

- [docs/partition-layout.md](docs/partition-layout.md)：分区布局、8 GiB rootfs 分区创建与 ext3 参数。
- [docs/bootloader-install.md](docs/bootloader-install.md)：直接安装 m1n1（无 Linux）流程（含默认启动盘图标与 m1n1 白色 Ewok logo 打标）。
- [docs/macos-install.md](docs/macos-install.md)：在 macOS 上构建、制作 rootfs 镜像、部署 ESP 与启动验证。
- [docs/firmware.md](docs/firmware.md)：Wi-Fi `guam`、蓝牙 `guam-a/guam-u`、设备树 BTBF 校准、AVD 固件与触控板 `tpmtfw-j604.bin` 准备。
- [docs/driver-progress.md](docs/driver-progress.md)：驱动/子系统进度与 MacBook Pro 专属缺口。

## 目录结构

`apple/m4` 是 SoC 家族共享树，本目录（`skus/macbookpro`）是 MacBook Pro SKU 的构建入口与板级差异：

```text
../../（apple/m4 家族共享树）
  include/     平台共享头文件 apple_m4_platform.h / m4_pgl.h
  efi/         UEFI 启动器与 bootstrap 构建（SKU=macbookpro 参数化）
                 main.c      -> BOOTAA64.EFI
                 Makefile    -> KERNEL.BIN + 16 MiB INITRAMFS.IMG
  kernel/      EwokOS 内核（默认 10 核 SMP，16K 页）
  system/      共用驱动与库的源码池（无 Makefile，构建入口在 SKU 目录）
../sku.mk      SKU 解析片段：SKU=（或 HW=）选定 SKU 并引入其 make.inc
本目录（skus/macbookpro）
  Makefile     系统构建入口：basic / desktop / kernel / efi
  drivers/     板级差异驱动（displayd ATC/DCP 调校、SMC powerd、mtphid、
               kbdlightd 等），安装到 /drivers/macbookpro.m4/
  libs/        kuda / m4pglc / agx / bsp 板级后端
  bin/         板级覆盖的共享源文件
  etc/         启动 profile、kernel.conf、桌面配置
  docs/        安装、分区、固件与驱动进度文档
  tools/m1n1-install/  直接 m1n1 安装、恢复、图标/logo 工具
  tools/firmware/      J604 触控板 Multitouch.im4p -> tpmtfw-j604.bin 转换工具
```

## 构建（macOS）

前置工具：

```bash
git submodule update --init hardwares projects
xcode-select --install
brew install --cask gcc-aarch64-embedded
brew install e2fsprogs e2tools
export PATH="/opt/homebrew/opt/e2fsprogs/sbin:$PATH"
```

首次构建前按 [docs/firmware.md](docs/firmware.md) 准备 `hardwares/apple/m4/firmware/macbookpro/`（git 忽略）。不要把其他机器的 BTBF 校准文件拷入本机；校准必须从本机设备树属性 `bluetooth-taurus-calibration-bf` 提取。

```bash
make -C hardwares/apple/m4/skus/macbookpro kernel -j"$(sysctl -n hw.ncpu)"
make -C hardwares/apple/m4/skus/macbookpro desktop_sys -j1
make -C projects/opengl HW=macbookpro.m4 ARCH=aarch64 -j1
make -C projects/imgui HW=macbookpro.m4 ARCH=aarch64 -j1
make -C hardwares/apple/m4/skus/macbookpro desktop -j1
make -C hardwares/apple/m4/skus/macbookpro efi
```

说明：

- `system` 目标需加 `-j1`，避免共享 `projects/llm` 库并发归档损坏 `libllmtok.a`。
- `system desktop` 会构建 Python/PyTorch/vLLM/SGLang 与桌面；`projects/Python/3.12/Makefile` 已兼容缺少 `libgcc_eh.a` 的裸金属工具链。
- 共享项目通过板级能力开关 `BOARD_KUDA_LIB_DIR`、`BOARD_KLLM_SHARED_OPS`、`BOARD_KLLM_GPU_LIBS`、`BOARD_LLM_GPU_LIBS` 适配 `HW=macbookpro.m4`，不在共享项目中增加板名分支。

## 更新与部署

直接 m1n1 第二引导步骤见 [docs/bootloader-install.md](docs/bootloader-install.md)，rootfs 与 ESP 部署见 [docs/macos-install.md](docs/macos-install.md)。板级工具位于 [tools/m1n1-install/](tools/m1n1-install/README.md)。

部署资产中默认包含新的透明背景启动盘图标 `tools/m1n1-install/ewokos_startup_disk.icns`；`prepare_j604_assets.py` 默认用 `docs/images/ewokos_boot_logo_inverted.png` 替换 m1n1 stage2 的 boot logo。

## 已验证事项

- 内核、EFI 启动器、系统库/驱动与桌面/推理栈离线构建通过；
- 目标机分区、APFS stub、ESP 写入、本地 `bless`、1TR `finish_1tr.sh`（`bputil -nc` + `kmutil configure-boot`）通过；
- 8 GiB ext3 rootfs 写入与哈希回读校验通过；
- 目标机已通过 m1n1/U-Boot EFI 启动 EwokOS；内建面板 DCP 120Hz、内建键盘与触控板可用。

WiFi 凭据与设备个体校准数据不进入仓库。
