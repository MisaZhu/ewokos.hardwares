# 从 macOS 独立安装 EwokOS（Mac mini M4）

本文只使用 macOS 自带工具和 Homebrew 工具完成构建、制作 ext3 rootfs、写入 NVMe 分区及部署 ESP，不依赖其他系统环境。

## 0. 前提

- 目标机：Apple M4 Mac mini（Mac16,10 / J773g / T8132），分区布局见 [partition-layout.md](partition-layout.md)。
- 目标盘已完成**第二引导**安装（APFS 启动 stub + m1n1/U-Boot 链 + 配对 Recovery 最终化），且存在 512 MiB ESP（p4，典型设备号 `disk0s4`，FAT32，卷标 `EWOKOS_EFI`）和 8 GiB rootfs 分区（基线为 p5，典型设备号 `disk0s5`，卷标目标 `ewokos-root`）。尚未安装第二引导时，先按 [bootloader-install.md](bootloader-install.md) 完成；若尚未建立 8 GiB 分区，请先在 macOS 磁盘工具的空闲空间上创建 8 GiB 非 APFS 分区，不要缩小或改写已有 APFS 系统卷，也不要碰恢复分区。
- 目标盘已有可加载 `/EFI/BOOT/BOOTAA64.EFI` 的 Apple Silicon UEFI 固件环境（m1n1/U-Boot EFI 链）；若已有 `/EFI/BOOT/BOOTAA64.EFI`，先备份到本机。未安装该环境时，先按 [bootloader-install.md](bootloader-install.md) 完成第二引导安装。
- 警告：向 `/dev/rdiskXsY` 写入会覆盖该分区全部数据。务必用 `diskutil list` 和容量核对设备号。

## 1. macOS 工具准备

```bash
git submodule update --init hardwares projects
xcode-select --install
brew install --cask gcc-aarch64-embedded
brew install e2fsprogs e2tools
export PATH="/opt/homebrew/opt/e2fsprogs/sbin:$PATH"
```

确认交叉工具链和 ext 工具在 `PATH` 中：

```bash
which aarch64-none-elf-gcc aarch64-none-elf-ld aarch64-none-elf-objcopy
which mke2fs debugfs e2fsck e2cp
python3 --version
```

`gcc-aarch64-embedded` 提供 `aarch64-none-elf-*` 工具链；`e2fsprogs` 提供 `mke2fs/debugfs/e2fsck`，`e2tools` 提供 `e2cp`。`python3` 用于 `efi/mkpefi.py` 生成 `BOOTAA64.EFI`。

## 2. 构建设备产物

首次构建前按 [firmware.md](firmware.md) 准备 `hardwares/apple/m4/firmware/macmini/`。

```bash
REPO=/path/to/ewokos
cd "$REPO"

# 1) 内核
make -C hardwares/apple/m4/skus/macmini kernel -j"$(sysctl -n hw.ncpu)"

# 2) 系统基础库/驱动/桌面头文件（系统构建使用串行，避免共享 llm 库并发归档竞态）
make -C hardwares/apple/m4/skus/macmini desktop_sys -j1

# 3) 3D 桌面示例依赖的项目库
make -C projects/opengl HW=macmini.m4 ARCH=aarch64 -j1
make -C projects/imgui HW=macmini.m4 ARCH=aarch64 -j1

# 4) 完整桌面与推理栈，并整理持久 rootfs staging
make -C hardwares/apple/m4/skus/macmini desktop -j1

# 5) 打包 UEFI 启动器与最小 bootstrap initramfs
make -C hardwares/apple/m4/skus/macmini efi
```

说明：

- `system` 目标需加 `-j1`；并行构建共享 `projects/llm` 库可能导致 `libllmtok.a` 归档竞态。
- `kernel`：生成 `hardwares/apple/m4/skus/macmini/build/kernel/kernel.bin`（默认 10 核 SMP 构建）。
- `system desktop_sys`：构建系统库、驱动、xwin 用户态与桌面头文件，为后续项目库准备 SDK。
- `projects/opengl`、`projects/imgui`：向 `system/build_aarch64/macmini.m4/` 安装 `libEGL.a`、`libGLESv2.a`、`libimgui_gles.a` 及对应头文件；缺少它们时 `system desktop` 的 3D 示例（`ocean`/`teapot`）会链接失败。
- `system desktop`：生成完整用户态、桌面与 Python/PyTorch/vLLM/SGLang，最终整理到 `hardwares/apple/m4/skus/macmini/build_aarch64/`。
- `efi bundle`：生成 `BOOTAA64.EFI`、`KERNEL.BIN` 和 16 MiB ext3 `INITRAMFS.IMG`（bootstrap-only）。

检查启动目录中的 `/etc/kernel/kernel.conf` 必须为：

```text
rootfs = nvme
```

检查 `/etc/init.ramfs.rd` 为最小 bootstrap，持久服务与 X 桌面在 `hardwares/apple/m4/skus/macmini/build_aarch64/etc/init.rd` 中启动。

## 3. 在 macOS 上制作 8 GiB ext3 rootfs 镜像

```bash
REPO=/path/to/ewokos
STAGE="$REPO/hardwares/apple/m4/skus/macmini/build_aarch64"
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
debugfs -R 'stat /tmp' "$IMG"
# 期望 Mode: 01777，User/Group: 0/0
dumpe2fs -h "$IMG" | grep 'Filesystem features'
```

文件系统特性应为 `has_journal ext_attr resize_inode dir_index filetype sparse_super large_file` 的组合，不能包含 `64bit`、`metadata_csum` 等 ext4-only 特性。

### 可选：注入本地 WiFi 配置

仓库内的 `/etc/wlan/network.json` 是空模板，凭据不得提交到仓库。需要在首次启动即联网时，将本机生成的配置注入镜像（按 wland 支持的 JSON 格式填写），文件留在 `$WORK`：

```bash
e2cp "$WORK/network.json" "$IMG:/etc/wlan/network.json"
e2fsck -f -n "$IMG"
```

不联网时保留空模板即可，启动后可通过桌面或本地配置再写入。

## 4. 将 rootfs 写入目标分区

先用 `diskutil list` 确认目标卷：

```bash
diskutil list
# 找到 8 GiB 的分区，例如 /dev/disk0s5；确认其容量为 8,589,934,592 B
diskutil info /dev/disk0s5 | grep -E 'Device Node|Disk Size|Volume Name'
```

如果 p5 尚未创建：在 macOS 磁盘工具中，把磁盘空闲空间新建为约 8 GiB 的 **Linux Filesystem** 分区（不要格式化为 APFS/HFS/FAT，也不要在已有 rootfs 上覆盖前未确认设备号）；它应位于 ESP 之后、恢复分区之前。创建后用 `diskutil list` 核对分区类型与大小，再执行下面的写入。

确认无误后写入（将 `disk0s5` 替换为实际设备号）：

```bash
diskutil unmount /dev/disk0s5 2>/dev/null || true
sudo dd if="$IMG" of=/dev/rdisk0s5 bs=4m
sync
```

## 5. 部署 ESP 载荷

挂载 p4（FAT32；将 `disk0s4` 替换为实际设备号）：

```bash
diskutil mount /dev/disk0s4
# 以实际挂载点为准；不同第二引导安装器生成的卷标可能不是 EWOKOS_EFI
ESP=$(diskutil info -plist /dev/disk0s4 | plutil -extract MountPoint raw -o - -)
echo "$ESP"
# 可选：把卷标统一为 EWOKOS_EFI，便于与文档/基线一致
# diskutil rename /dev/disk0s4 EWOKOS_EFI
```

部署前确认第二引导 stage2 仍在 ESP 上，并且不要删除或覆盖它：

```bash
[ -f "$ESP/m1n1/boot.bin" ] || { echo "missing $ESP/m1n1/boot.bin: reinstall second boot first"; exit 1; }
sudo mkdir -p "$ESP/EFI/BOOT" "$ESP/EFI/EWOKOS"

# 首次覆盖前备份现有 EFI 目录和 BOOTAA64.EFI
if [ ! -d "$WORK/esp-backup" ]; then
  mkdir -p "$WORK/esp-backup"
  cp -R "$ESP/EFI/." "$WORK/esp-backup/"
fi
if [ -f "$ESP/EFI/BOOT/BOOTAA64.EFI" ] && [ ! -f "$WORK/BOOTAA64.EFI.bak" ]; then
  cp "$ESP/EFI/BOOT/BOOTAA64.EFI" "$WORK/BOOTAA64.EFI.bak"
fi

sudo cp "$REPO/hardwares/apple/m4/skus/macmini/build/efi/BOOTAA64.EFI" "$ESP/EFI/BOOT/BOOTAA64.EFI"
sudo cp "$REPO/hardwares/apple/m4/skus/macmini/build/efi/KERNEL.BIN" "$ESP/EFI/EWOKOS/KERNEL.BIN"
sudo cp "$REPO/hardwares/apple/m4/skus/macmini/build/efi/INITRAMFS.IMG" "$ESP/EFI/EWOKOS/INITRAMFS.IMG"

sync
md5 "$ESP/EFI/BOOT/BOOTAA64.EFI" "$ESP/EFI/EWOKOS/KERNEL.BIN" "$ESP/EFI/EWOKOS/INITRAMFS.IMG"
ls -l "$ESP/m1n1/boot.bin"
diskutil unmount "$ESP"
```

说明：启动器默认直接加载 EwokOS；ESP 中第二引导的 `/m1n1/boot.bin` 以及其他原有启动文件必须保留不动。

## 6. 首次启动与验证

1. 保持显示器/键盘连接，正常重启目标机。
2. 第二引导进入 UEFI 环境后加载 `BOOTAA64.EFI`，默认直接进入 EwokOS，bootstrap 挂载 NVMe ext3 rootfs 并启动持久桌面。
3. boot chain 的 WD1 守卫保持 armed，`powerd` 从启动起持续 ping；若 EwokOS 卡死或驱动挂起，看门狗会整机复位并重新进入 EwokOS；修复 rootfs/ESP 后重启即可。
4. 可在 EwokOS 终端执行 `/bin/uname -a` 验证系统标识，`/bin/ps` 确认桌面相关服务存活。

## 7. 进入 macOS / 恢复

- 需要进入 macOS 时，开机通过 macOS 启动选择器选择 macOS 系统卷。
- 若 ESP 写坏或需要恢复原引导程序：在 macOS 中把 `$WORK/BOOTAA64.EFI.bak` 复制回 `/EFI/BOOT/BOOTAA64.EFI`。
- 修改 rootfs 后必须重新制作镜像再用 `dd` 覆盖 p5，并重新运行 `e2fsck -f -n` 确认干净；不要在旧分区上增量涂抹未同步的数据块。
