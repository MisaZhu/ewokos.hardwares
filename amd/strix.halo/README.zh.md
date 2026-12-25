# EwokOS on AMD Strix Halo (x86-64)

> 语言: [English](README.md) | **中文**

AMD Ryzen AI Max+ 395 / Radeon 8060S（gfx1151）平台移植。系统支持 UEFI 与
Legacy BIOS 两条引导路径；真机默认使用 UEFI + ext3 根分区，QEMU 可覆盖
`-M pc`/`-M q35` 两种机型。

- 完整构建、制盘、启动与 LLM 跑分流程见
  [docs/benchmark/strix-halo-step-by-step.zh.md](../../../docs/benchmark/strix-halo-step-by-step.zh.md)
  （[English](../../../docs/benchmark/strix-halo-step-by-step.md)）。
- 板级驱动缺陷与调试记录见 `docs/`。

## 硬件

| 部件 | 型号 / 接口 |
|---|---|
| SoC | AMD Ryzen AI Max+ 395，x86-64，多核 SMP |
| GPU | Radeon 8060S，GC 11.5.1 / gfx1151，40 CU，LPDDR5X 统一内存 |
| NPU | XDNA2，`1022:17f0`，MES/邮箱队列 |
| 存储 | NVMe（根分区 p2 ext3）；另有 SDHCI/RTS525A 读卡器 |
| 网络 | RTL8125 2.5GbE + AQC113 10GbE；MT7925 Wi-Fi/BT |
| 显示 | DCN35，GOP 帧缓冲，4K 扫描输出 |
| 输入 | USB HID 键鼠（xHCI/UHCI） |
| 固件 | UEFI（默认）或 Legacy BIOS |

## 目录结构

```text
build.sh              板级构建入口：kernel / system / projects
kernel/               EwokOS 内核
  bsp/                x86-64 启动、ACPI/IOAPIC/IOMMU/MSI-X、UART/VGA、存储
  boot/               BIOS 与 UEFI loader、镜像布局
  scripts/            QEMU/真机回归与宿主侧单元测试
  config.mk           内核配置
system/               板级用户态与驱动
  libs/bsp/           板级 BSP：PCIe、NVMe/AHCI、xHCI、网卡、Wi-Fi/BT、
                      DCN 显示、gfx1151 compute/G2D/G3D、NPU、音频
  libs/kuda/          gfx1151 的 KUDA BSP 后端（独占 + g2dd 通道）
                      与算子镜像构建入口
  libs/gfx1151compiler/ portablegl 的 gfx1151 预编译后端
  drivers/            板级守护进程与诊断工具（display、net、nvme、wlan、
                      bt、gpuinfo、tempinfo 等）
  etc/                basic / gui / network / xwin profile 与 kernel.conf
  build_x86/          final 暂存（打包与部署从这里取）
include/              平台头文件（ACPI/IOMMU/MSI-X/bootinfo）
firmware/             GPU/网卡/蓝牙固件落位
tools/                制盘、ESP/GRUB 安装、initramfs、看门狗与镜像工具
docs/                 板级设计、调试与差异说明
```

GPU 算子镜像来自共享的 `projects/kuda` 源码树；与 8gen3、Orin Nano 一样，
板级目录只保存该平台的 BSP 后端、测试和镜像构建规则。

## 启动链

### UEFI（默认）

```text
UEFI -> \EFI\ewokos\BOOTX64.EFI
     -> 读取同目录 KERNEL.ELF 与 ROOTFS.IMG
     -> ExitBootServices 后跳入内核
     -> /sbin/init 挂载 bootstrap rootfs
     -> 按 kernel.conf 选择 NVMe 根分区并 switchroot
     -> 完整 /etc/init.rd 启动 logd/display/network/sshd
```

`ROOTFS.IMG` 可以是 16MB bootstrap initramfs，也可以直接是内存盘 rootfs;
两种模式由镜像内容决定，内核不区分。

### Legacy BIOS

MBR 引导扇区读取内核裸镜像并跳入长模式；根文件系统仍由磁盘分区提供。
BIOS 路径主要用于兼容性与 QEMU 回归。

## 构建

构建在 x86-64 Linux 主机上原生完成。系统编译器预定义 `__linux__` 等宏，
`build.sh` 会统一 undefine，使代码走 EwokOS 而非 Linux 分支。

```bash
cd hardwares/amd/strix.halo

./build.sh kernel            # -> kernel/kernel.elf, kernel/kernel.img
./build.sh system            # -> system/build_x86/ 完整 rootfs
./build.sh projects          # kuda 核心库 + llm（可选，LLM 用例需要）
./build.sh tools             # tco-guard 等板级测试工具（可选）
./build.sh system final      # 把 projects 产物并入最终 rootfs
make -C system initramfs     # -> system/initramfs.img（16MB bootstrap）
```

常用变体：

```bash
./build.sh system basic      # 控制台 profile
./build.sh system sd ROOTFS_MB=256   # -> system/root_x86.img
./build.sh system clean      # 清理用户态产物
```

### GPU 算子镜像

`system/libs/kuda/Makefile` 的 `all` 会产出：

```text
system/build_x86/strix.halo/rootfs/lib/kuda/ops.gfx1151   # 构建暂存
system/build_x86/lib/kuda/ops.gfx1151                     # final 后可部署
```

规则优先用 `projects/kudacc/bin/kudacc` 从
`projects/kuda/scripts/ops_all.cu` 重新生成；构建机没有 kudacc 时安装
`projects/kuda/cubin/ops.gfx1151` 预编译镜像并打印来源。单独生成：

```bash
make -C projects/kudacc
make -C hardwares/amd/strix.halo/system/libs/kuda image \
     KUDACC=$PWD/projects/kudacc/bin/kudacc
```

镜像与 `projects/kuda/cubin/ops.gfx1151` 应逐字节一致；不一致时先核对
`ops_all.cu` 的编译开关（`KUDACC_AMDGPU`）和 kudacc 版本。

### GUI 存活时的 KUDA 计算（g2dd 通道）

native `llm`/kudacc 路径独占打开 GPU。对于带 GUI 板卡上的框架栈
（PyTorch/vLLM/SGLang），`libs/kuda` 还可构建 **g2dd 通道后端**
（`make KUDA_BACKEND=backend_g2d`，`src/backend_g2d.c`）：KUDA 经
`G2D_DEV_CNTL_CL_DISPATCH_KARG` verb 搭乘守护进程的 CL 通道，而不重新
初始化硬件，计算与渲染共享 g2dd 自启动持有的 MES 队列。`kuMemAlloc`
返回内核 sys_dma 池的客户端 VA（`dma_alloc`：从通用 RAM 按
kernel.conf `contig_phy_range` 范围取物理连续 NOCACHE 段，不受 1GB shm
窗口限制——大模型的设备内存随板载 RAM 扩展）；后端在派发前把它们转换成
物理地址（daemon 把物理基址映射进 GART）。fence 等待停靠在定时器上，空闲 daemon 约 0% CPU。
MES 每次启动只接受一次队列建立——更换 g2dd 二进制必须 reboot，不能
热重启。

上板验证（GUI 存活）：torch matmul 精确（ones(256)² = 256），SGLang
子集 39 用例套件在真实 GPU 上 0.94s 通过，期间 g2dd 空闲 0% CPU。

## 部署与启动

板级镜像由三部分组成：

| 文件 | 目标位置 | 说明 |
|---|---|---|
| `kernel/kernel.elf` | ESP `/EFI/ewokos/KERNEL.ELF` | UEFI/GRUB 共用 |
| `system/initramfs.img` | ESP `/EFI/ewokos/ROOTFS.IMG` | bootstrap 根 |
| `system/root_x86.img` | 根分区 p2（ext3） | 持久 rootfs |

`tools/install-grub.sh` 与 `tools/install-esp.sh` 提供参考安装流程；也可以
直接把上述文件复制到已有 ESP 与根分区。部署后校验：

```bash
sha256sum kernel/kernel.elf system/initramfs.img system/root_x86.img
```

启动后在平台控制台应看到：

```text
kuda: gfx1151 probe rc=0
```

无串口的机器通过 GOP/VGA 控制台观察内核日志；完整系统起来后可执行
`gpuinfo -L`、`gpuinfo -M` 检查显示与 GPU 状态。

### QEMU 回归

```bash
cd kernel
make run            # BIOS, -M pc
make run-uefi       # UEFI, -M pc
make run-q35        # BIOS, -M q35
make run-uefi-q35   # UEFI, -M q35
make run-xhci       # xHCI 键鼠
```

## GPU 与 LLM

compute 通路：

```text
llm / kuda 测试程序
  -> libkuda（projects 共享核心）
  -> libkudabsp（板级 gfx1151 后端）
  -> libbsp：PSP/MES 冷启动、compute HQD、GART、fence
  -> gfx1151 机器码（ops.gfx1151，kudacc 生成）
```

算子测试：

```bash
/bin/kuda_op_check /lib/kuda/ops.gfx1151
```

LLM 解码（模型文件放在 rootfs 根目录）：

```bash
/bin/llm --raw /llama.gguf --prompt France --tokens 32 --ctx 128 \
         --cubin /lib/kuda/ops.gfx1151
```

`--prof` 会逐 launch 同步并输出分类耗时，适合定位单个核，绝对值不能与
非 prof 档直接互比。

## 性能基线

Llama-3.2-1B-Instruct Q4_K_M，`--raw --prof --tokens 32 --ctx 128`，真机实测：

| 指标 | 值 |
|---|---|
| decode | 81.5 tok/s（381 ms / 32 token） |
| 纯拷贝带宽 | 196.4 GB/s |
| gemv q4k（融合） | 74.4 GB/s，1888 calls |
| gemv q6k | 59.0 GB/s |
| lm_head | 151.2 GB/s |
| attention | 20.4 µs/call |

1 GiB GART 孔径让约 0.74 GiB 权重常驻，避免每 token 重映射；融合 Q4K
把 q/k/v 与 gate/up 合成一次 launch，q4k 调用数由 3168 降到 1888。关闭
融合（`KUDA_GEMV3=0`）时同一构建约 75.1 tok/s，更早的 512 MiB 孔径基线
约 70.5 tok/s。

## 已知边界

- 一次启动只做一次 GPU 冷初始化；同一系统内重复冷启动 MES 会失败，测试
  多组配置时应逐次重启。
- GART 为 4 KiB 页映射，容量 1 GiB；超出后映射函数会淘汰未引用项。
- 显示/G3D 仅覆盖已移植的 portablegl 后端；通用 GLSL 几何与纹理管线未完成。
- NPU 已完成邮箱与上下文配置取证，通用推理执行尚未接入。
- 无串口机器只能依赖 GOP/VGA 与持久日志定位早期问题。

## 相关文档

- [Step by step（中文）](../../../docs/benchmark/strix-halo-step-by-step.zh.md)
- [Step by step（English）](../../../docs/benchmark/strix-halo-step-by-step.md)
- [板级改动差异](docs/ewokos-main-tree-changes.patch)