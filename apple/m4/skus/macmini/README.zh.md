# Apple M4 Mac mini（Mac16,10 / J773g / T8132）EwokOS 基线

> 语言: [English](README.md) | **中文**

本目录是 EwokOS 在 Apple M4 Mac mini 上的基线移植，目标机为 10 核 M4（4P + 6E）、16 GiB 内存、256 GB 级 NVMe。系统从 ESP 上的 UEFI 启动器引导，由最小 bootstrap initramfs 挂载 NVMe ext3 持久 rootfs，再在持久根中启动完整桌面和服务。

## 文档

- [docs/partition-layout.md](docs/partition-layout.md)：分区布局、8 GiB rootfs 分区创建与 ext3 参数。
- [docs/bootloader-install.md](docs/bootloader-install.md)：直接安装 m1n1（无 Linux）流程（含默认启动盘图标与 m1n1 白色 Ewok logo 品牌化）。
- [docs/macos-install.md](docs/macos-install.md)：从 macOS 独立完成构建、rootfs 镜像制作、写入分区、部署 ESP 与启动验证。
- [docs/firmware.md](docs/firmware.md)：从 macOS 恢复映像与目标机 FactoryData 获取 Wi-Fi/蓝牙/AVD 固件并放入本地 `firmware/` 目录（该目录不入库）。
- [docs/driver-progress.md](docs/driver-progress.md)：各驱动/子系统真机验证进度与待完成项。

## 目录结构

`apple/m4` 是 SoC 家族共享树，本目录（`skus/macmini`）是 Mac mini SKU 的构建入口与板级差异：

```text
../../（apple/m4 家族共享树）
  include/    平台共享头文件 apple_m4_platform.h / m4_pgl.h
  efi/        UEFI 启动器与 bootstrap 构建（SKU=macmini 参数化）
                main.c      -> BOOTAA64.EFI
                Makefile    -> KERNEL.BIN + 16 MiB INITRAMFS.IMG
  kernel/     EwokOS 内核（默认 10 核 SMP，16K 页）
  system/     共用驱动与库的源码池（无 Makefile，构建入口在 SKU 目录）
../sku.mk     SKU 解析片段：SKU=（或 HW=）选定 SKU 并引入其 make.inc
本目录（skus/macmini）
  Makefile    系统构建入口：basic / desktop / kernel / efi
  drivers/    与共享池不同的板级驱动源文件（displayd/powerd/wlan/...）
  libs/       kuda / m4pglc 板级后端
  bin/        板级覆盖的共享源文件
  etc/        启动 profile、kernel.conf、桌面配置
  docs/       基线文档（分区、第二引导安装、macOS 安装、固件、驱动进度）
  tools/m1n1-install/  直接 m1n1 安装、恢复、图标/logo 工具
```

## 启动链

1. Apple Silicon 固件环境加载 ESP 的 `/EFI/BOOT/BOOTAA64.EFI`。
2. `BOOTAA64.EFI` 默认直接加载 `/EFI/EWOKOS/KERNEL.BIN` 与 `/EFI/EWOKOS/INITRAMFS.IMG` 后跳转内核；启动链已武装的 60 秒 WD1 守卫保持武装，由 `powerd` 持续喂狗（启动器自身只在致命错误时编程 WD1 强制复位）。
3. `INITRAMFS.IMG` 只包含最小 bootstrap：读取 `/etc/kernel/kernel.conf` 的 `rootfs = nvme`，启动 `timerd`、`ramfsd /tmp`、`sessiond`、救援终端 `ttyd`，由 `sdfsd -n /` 挂载 NVMe ext3 分区并 `switchroot`。
4. 持久 rootfs 的 `/etc/init.rd` 启动网络、音频、视频解码、GPU/显示、USB/蓝牙、电源管理、字体与 X 桌面。

完整 rootfs 与 bootstrap 镜像严格分离：bootstrap 约 20 个启动文件，持久 rootfs 承载全部服务和桌面应用。持久 rootfs 必须包含 mode 1777 的 `/tmp` 目录（`make -C hardwares/apple/m4/skus/macmini desktop` 会自动创建）。

## 构建（macOS）

前置工具：

```bash
git submodule update --init hardwares projects
xcode-select --install
brew install --cask gcc-aarch64-embedded
brew install e2fsprogs e2tools
export PATH="/opt/homebrew/opt/e2fsprogs/sbin:$PATH"
```

`gcc-aarch64-embedded` 提供 `aarch64-none-elf-gcc` / `aarch64-none-elf-ld` / `aarch64-none-elf-objcopy`，`e2fsprogs` 与 `e2tools` 提供 `mke2fs`/`debugfs`/`e2fsck`/`e2cp`。首次构建前按 [docs/firmware.md](docs/firmware.md) 准备 `hardwares/apple/m4/firmware/macmini/`（git 忽略）。

```bash
make -C hardwares/apple/m4/skus/macmini kernel -j"$(sysctl -n hw.ncpu)"
make -C hardwares/apple/m4/skus/macmini desktop_sys -j1
make -C projects/opengl HW=macmini.m4 ARCH=aarch64 -j1
make -C projects/imgui HW=macmini.m4 ARCH=aarch64 -j1
make -C hardwares/apple/m4/skus/macmini desktop -j1
make -C hardwares/apple/m4/skus/macmini efi
```

`projects/opengl` 与 `projects/imgui` 必须在 `system desktop` 的 3D 示例阶段之前构建，以安装 `libEGL.a`、`libGLESv2.a` 和 `libimgui_gles.a`。

产物：

- `hardwares/apple/m4/skus/macmini/build/efi/BOOTAA64.EFI`：UEFI 启动器；
- `hardwares/apple/m4/skus/macmini/build/efi/KERNEL.BIN`：EwokOS 内核；
- `hardwares/apple/m4/skus/macmini/build/efi/INITRAMFS.IMG`：16 MiB ext3 最小 bootstrap；
- `hardwares/apple/m4/skus/macmini/build_aarch64/`：完整持久 rootfs 目录树。

## 安装与使用

安装步骤见 [docs/macos-install.md](docs/macos-install.md)。安装完成后重启默认直接进入 EwokOS，无需额外的启动标记；需要进入 macOS 时在开机启动选择器中选择 macOS。

WiFi 凭据不进入仓库：`system/drivers/wlan/network.json` 保持空模板，由部署者在本地注入。
