# 从 macOS 独立安装 EwokOS（MacBook Pro 14 英寸 M4）

本文只使用 macOS 自带工具和 Homebrew 工具完成构建、制作 ext3 rootfs、写入 NVMe 分区及部署 ESP。

## 0. 前提

- 目标机：Apple MacBook Pro 14 英寸 M4（`Mac16,1` / `J604AP` / `T8132`）；
- 目标盘已完成**直接 m1n1 第二引导**（APFS 启动 stub + m1n1/U-Boot EFI 链 + 配对 Recovery 最终化，见 [bootloader-install.md](bootloader-install.md)），且存在 512 MiB ESP（FAT32，卷标 `EWOKOS_EFI`，设备号以 `diskutil list` 为准）；
- 若尚未建立 8 GiB EwokOS rootfs 分区，按 [partition-layout.md](partition-layout.md) 第 4 节创建（位于 macOS 容器之后，类型 GPT Linux Filesystem，未格式化）；
- 警告：向 `/dev/rdiskXsY` 写入会覆盖该分区全部数据。务必用 `diskutil list` 和容量核对设备号。

## 1. macOS 工具准备

```bash
git submodule update --init hardwares projects
xcode-select --install
brew install --cask gcc-aarch64-embedded
brew install e2fsprogs e2tools
export PATH="/opt/homebrew/opt/e2fsprogs/sbin:$PATH"
```

确认工具：

```bash
which aarch64-none-elf-gcc aarch64-none-elf-ld aarch64-none-elf-objcopy
which mke2fs debugfs e2fsck e2cp
python3 --version
```

`gcc-aarch64-embedded` 提供 `aarch64-none-elf-*`；`e2fsprogs` 提供 `mke2fs/debugfs/e2fsck`，`e2tools` 提供 `e2cp`；`python3` 用于 `efi/mkpefi.py` 生成 `BOOTAA64.EFI`。

## 2. 构建设备产物

首次构建前按 [firmware.md](firmware.md) 准备 `hardwares/apple/m4/firmware/macbookpro/`。

```bash
REPO=/path/to/ewokos
cd "$REPO"

# 1) 内核
make -C hardwares/apple/m4/skus/macbookpro kernel -j"$(sysctl -n hw.ncpu)"

# 2) 系统基础库/驱动/桌面头文件（系统构建使用串行，避免共享 llm 库并发归档竞态）
make -C hardwares/apple/m4/skus/macbookpro desktop_sys -j1

# 3) 3D 桌面示例依赖的项目库
make -C projects/opengl HW=macbookpro.m4 ARCH=aarch64 -j1
make -C projects/imgui HW=macbookpro.m4 ARCH=aarch64 -j1

# 4) 完整桌面与推理栈，并整理持久 rootfs staging
make -C hardwares/apple/m4/skus/macbookpro desktop -j1

# 5) 打包 UEFI 启动器与最小 bootstrap initramfs
make -C hardwares/apple/m4/skus/macbookpro efi
```

说明：

- `system` 目标需加 `-j1`；并行构建共享 `projects/llm` 库可能导致 `libllmtok.a` 归档竞态。
- `projects/Python/3.12/Makefile` 已兼容缺少 `libgcc_eh.a` 的裸金属工具链。
- `kernel`：生成 `hardwares/apple/m4/skus/macbookpro/build/kernel/kernel.bin`（默认 10 核 SMP）。
- `system desktop_sys`：构建系统库、驱动、xwin 用户态与桌面头文件。
- `projects/opengl`、`projects/imgui`：向 `system/build_aarch64/macbookpro.m4/` 安装 `libEGL.a`、`libGLESv2.a`、`libimgui_gles.a` 及头文件；缺少时 `system desktop` 的 3D 示例会链接失败。
- `system desktop`：生成完整用户态、桌面与 Python/PyTorch/vLLM/SGLang，最终整理到 `hardwares/apple/m4/skus/macbookpro/build_aarch64/`。
- `efi bundle`：生成 `BOOTAA64.EFI`、`KERNEL.BIN` 和 16 MiB ext3 `INITRAMFS.IMG`（bootstrap-only）。

检查启动目录中的 `/etc/kernel/kernel.conf` 必须为 `rootfs = nvme`；`/etc/init.ramfs.rd` 为最小 bootstrap，持久服务与桌面在 `system/build_aarch64/etc/init.rd` 中启动。ESP 部署时保留直接 m1n1 stage1 已写入的 `/m1n1/boot.bin`，新增 `/EFI/BOOT/BOOTAA64.EFI`、`/EFI/EWOKOS/KERNEL.BIN`、`/EFI/EWOKOS/INITRAMFS.IMG`。

## 3. 制作 8 GiB ext3 rootfs 镜像

```bash
REPO=/path/to/ewokos
STAGE="$REPO/hardwares/apple/m4/skus/macbookpro/build_aarch64"
WORK="$HOME/ewokos-m4-install"
mkdir -p "$WORK"
IMG="$WORK/ewokos-rootfs.ext3"

# 8 GiB 原始镜像
dd if=/dev/zero of="$IMG" bs=1m count=8192

# 创建与 EwokOS 兼容的 ext3 并填入完整 rootfs
mke2fs -q -t ext3 -b 4096 -I 128 -J size=4 -L ewokos-root -d "$STAGE" "$IMG"

# macOS 下把全部目录/文件归一化为 uid=0、gid=0
( cd "$STAGE" && find . -mindepth 1 | LC_ALL=C sort | while IFS= read -r p; do
    printf 'sif "%s" uid 0\nsif "%s" gid 0\n' "${p#.}" "${p#.}"
  done ) > "$WORK/fix-owner.debugfs"
debugfs -w -f "$WORK/fix-owner.debugfs" "$IMG" >/dev/null

# 校验文件系统完整性
e2fsck -f -n "$IMG"
```

检查关键权限与特性：

```bash
debugfs -R 'stat /tmp' "$IMG"   # 期望 Mode: 01777，User/Group: 0/0
dumpe2fs -h "$IMG" | grep 'Filesystem features'
```

文件系统特性应包含 `has_journal ext_attr resize_inode dir_index filetype sparse_super large_file`，不能包含 `64bit`、`metadata_csum` 等 ext4-only 特性。

可选注入本地 WiFi 配置（凭据不提交仓库；不联网保留空模板即可）：

```bash
e2cp "$WORK/network.json" "$IMG:/etc/wlan/network.json"
e2fsck -f -n "$IMG"
```

## 4. 将 rootfs 写入目标分区

先用 `diskutil list` 确认 rootfs 分区，并填入实际设备号：

```bash
ROOTFS_DEV=disk0sX   # 实际的 8 GiB Linux Filesystem 分区
ESP_DEV=disk0sY      # 实际的 EWOKOS_EFI ESP 分区
diskutil info "/dev/$ROOTFS_DEV" | grep -E 'Device Identifier|Disk Size|Content'
```

若 rootfs 分区尚不存在，按 [partition-layout.md](partition-layout.md) 第 4 节创建；创建后核对容量为 `8,589,934,592 Bytes`，再执行写入：

```bash
diskutil unmount "/dev/$ROOTFS_DEV" 2>/dev/null || true
sudo dd if="$IMG" of="/dev/r${ROOTFS_DEV}" bs=4m
sync
```

## 5. 部署 ESP 载荷

挂载 ESP（通过 `diskutil info` 获取实际挂载点，不使用固定卷标路径；旧介质卷标若为 `EWOKOS`，可能与 stub 卷名冲突挂成 `EWOKOS 1`）：

```bash
diskutil mount "/dev/$ESP_DEV"
ESP=$(diskutil info -plist "/dev/$ESP_DEV" | plutil -extract MountPoint raw -o - -)
echo "$ESP"
```

部署前确认第二引导 stage2 仍在 ESP 上，不要删除或覆盖：

```bash
[ -f "$ESP/m1n1/boot.bin" ] || { echo "missing $ESP/m1n1/boot.bin: reinstall second boot first"; exit 1; }
sudo mkdir -p "$ESP/EFI/BOOT" "$ESP/EFI/EWOKOS"

# 首次覆盖前备份现有 EFI 内容
if [ ! -d "$WORK/esp-backup" ]; then
  mkdir -p "$WORK/esp-backup"
  cp -R "$ESP/EFI/." "$WORK/esp-backup/"
fi
if [ -f "$ESP/EFI/BOOT/BOOTAA64.EFI" ] && [ ! -f "$WORK/BOOTAA64.EFI.bak" ]; then
  cp "$ESP/EFI/BOOT/BOOTAA64.EFI" "$WORK/BOOTAA64.EFI.bak"
fi

sudo cp "$REPO/hardwares/apple/m4/skus/macbookpro/build/efi/BOOTAA64.EFI" "$ESP/EFI/BOOT/BOOTAA64.EFI"
sudo cp "$REPO/hardwares/apple/m4/skus/macbookpro/build/efi/KERNEL.BIN" "$ESP/EFI/EWOKOS/KERNEL.BIN"
sudo cp "$REPO/hardwares/apple/m4/skus/macbookpro/build/efi/INITRAMFS.IMG" "$ESP/EFI/EWOKOS/INITRAMFS.IMG"

sync
md5 "$ESP/EFI/BOOT/BOOTAA64.EFI" "$ESP/EFI/EWOKOS/KERNEL.BIN" "$ESP/EFI/EWOKOS/INITRAMFS.IMG"
ls -l "$ESP/m1n1/boot.bin"
diskutil unmount "$ESP"
```

## 6. 首次启动与验证

1. 保持供电并正常重启目标机；
2. 第二引导进入 UEFI 环境后加载 `BOOTAA64.EFI`，默认直接进入 EwokOS，bootstrap 挂载 NVMe ext3 rootfs 并启动持久桌面；
3. powerd 启动后会持续 ping WD1 守卫；若 EwokOS 卡死或驱动挂起，约 77 秒看门狗会整机复位并重新进入 EwokOS；修复 rootfs/ESP 后重启即可；
4. 可在 EwokOS 终端执行 `/bin/uname -a` 验证系统标识，`/bin/ps` 确认服务存活。

当前 MacBook Pro 板级状态：`displayd` 已验证 J604 内建面板 DCP（接管 iBoot 运行态会话，3024×1964@120Hz，74 行刘海可见区偏移；含软件调光回退/持久化及 `status` 查询）与外接 USB-C DP/HDMI 拓扑代码（含 AOP GPIO41 HDMI HPD、J604 ATC CIO 校准表、DCP RTKit 残留消息容错、外部显示 sleep/wake 与外接 DP 音频 OSSerialize 元素协商），失败时回退固件 framebuffer；内建键盘/触控板通过 DockChannel MTP 驱动 `mtphid` 接入 HID 输入栈并已上机验证（触控板需按 [firmware.md](firmware.md) 第 5 节准备 `tpmtfw-j604.bin`，支持 descriptor Report ID 分流、actuator device-controlled/host 波形、`haptic`、尺寸/工具分辨率、状态化手掌过滤、物理左右中键、两指水平/垂直滚动、三指中键、实体点击抖动抑制与 hoststate 查询）；已同步 Mac mini 基线的 AGX/G2D/G3D/NVMe 优化；音频六功放（含 AP GPIO15 SDZ、每功放 TDM slot 映射、ADT `amp-tx-zd-config` SDOUT 空闲槽配置、speaker-id 读取与 DP 音频休眠处理）、双 SPMI USB-PD（含 MagSafe 3 hpm5 初始化/状态）、三路 USB-C 主机、SMC 电池状态/充电限值与 93 路 J604 电源轨、键盘背光 PWM、GL9755 SD 读卡器驱动（含 SDHCI 分频修正、4-bit/high-speed、UHS SDR50/SDR104 1.8V、CMD19 调谐/周期重调谐、dart-apcie2 SDMA/PIO 回退与失败重试）已按 J604 拓扑调整；蓝牙校准优先从运行时 FDT 提取；合盖/电源键短按的 display sleep/wake 扇出已接入；硬件级系统深睡/唤醒、硬件面板背光、MagSafe 充电合约与 SD 电源复位时序实机验证、内部麦克风/相机/Touch ID 等仍待移植，详见 [driver-progress.md](driver-progress.md)。

## 7. 进入 macOS / 恢复

- 需要进入 macOS 时，关机后长按 Touch ID/电源键进入启动选择器，选择 macOS 系统卷。
- 若 ESP 写坏或需要恢复原引导程序：在 macOS 中把 `$WORK/BOOTAA64.EFI.bak` 复制回 `/EFI/BOOT/BOOTAA64.EFI`。
- 修改 rootfs 后必须重新制作镜像再用 `dd` 覆盖 rootfs 分区，并重新运行 `e2fsck -f -n` 确认干净；不要在旧分区上增量涂抹未同步的数据块。
