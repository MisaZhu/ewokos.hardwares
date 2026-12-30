# 安装第二引导（Apple Silicon m1n1 / U-Boot）

EwokOS 在 Mac mini M4 上不能像 x86 机器那样直接从普通 FAT32 启动分区加载任意 EFI 文件。Apple Silicon 的 iBoot 要求内部 NVMe 上先存在一个通过配对恢复（paired Recovery / 1TR）注册过自定义启动对象的 APFS System stub；由该 stub 加载第一阶段 `m1n1` 启动对象，再从 ESP 加载阶段二 `m1n1/boot.bin`（U-Boot/EFI 环境），最后才能加载 EwokOS 的 `EFI/BOOT/BOOTAA64.EFI`、`KERNEL.BIN` 与 `INITRAMFS.IMG`。

本文说明安装/修复第二引导的前置条件和 macOS 独立操作流程。完成本文后，再按 [macos-install.md](macos-install.md) 写入 EwokOS rootfs 并部署 ESP 载荷。若目标机已有可用的第二引导、ESP 和 rootfs，仅更新 EwokOS 时不需要重新执行本文。

```text
iBoot
  -> APFS 启动 stub（System 卷，基线卷名 EwokOS）
     -> 已注册的 stage1 启动对象（Finish Installation.app/Contents/Resources/boot.bin，m1n1）
        -> ESP /m1n1/boot.bin（stage2 m1n1/U-Boot）
           -> ESP /EFI/BOOT/BOOTAA64.EFI（EwokOS UEFI 启动器）
              -> /EFI/EWOKOS/KERNEL.BIN + INITRAMFS.IMG
```

## 1. 前置条件

### 1.1 硬件与现场

- 目标机：Apple M4 Mac mini（`Mac16,10` / `J773g` / `T8132`，主板标识 `j773gap`），使用**内部 NVMe**；不支持从外置磁盘启动。
- 必须连接显示器、键盘，并能操作机身电源键；Mac mini 的电源键位于机身底部靠后左侧。进入 1TR 和最终化过程不能只靠远程 SSH。
- 建议先做 ESP 与关键分区信息备份，并保持稳定供电，避免在分区、1TR 注册或首次启动阶段断电。

### 1.2 macOS 与系统固件

第二引导安装必须在目标机自带的内部 macOS 上执行，并满足以下最低版本（Mac mini M4 `j773g` 配置）：

- 内部 macOS 版本：**26.5 或更高**；
- 系统固件版本：**26.6.2 或更高**。以系统恢复固件版本文件为准，而不是只看运行中的 macOS 版本：

```bash
sysctl -n hw.model
# 期望：Mac16,10

uname -m
# 期望：arm64

sw_vers
plutil -p /System/Volumes/iSCPreboot/SFR/current/SystemVersion.plist | grep ProductVersion
# ProductVersion 必须 >= 26.6.2
```

若系统固件低于 26.6.2，先升级 macOS 并重启，再次核对 `ProductVersion`；旧固件、缺失该 plist 或非内部 macOS 启动都会被引导安装器拒绝。

### 1.3 管理员账户与安全状态

- 当前必须在本地控制台登录目标 macOS 的管理员账户，并且该账户是 **APFS Volume Owner（具有 SecureToken）**。安装和最终化都会要求输入本地短用户名（不是 Apple ID）及密码，1TR 中需要再次验证。
- 检查卷所有者：

```bash
sudo diskutil apfs listUsers / -plist | plutil -p -
```

如果看不到 Volume Owner 记录，先在正常 macOS 终端执行：

```bash
sudo diskutil apfs updatePreboot /
```

- 不能有正在进行的 FileVault 加密/解密转换：

```bash
fdesetup status
```

- 建议清理 Time Machine 本地快照，避免 macOS 容器无法缩小：

```bash
tmutil listlocalsnapshots /
# 如有 com.apple.TimeMachine.* 快照，备份完成后可清理：
# sudo tmutil deletelocalsnapshots /
```

### 1.4 磁盘空间与分区

基线布局见 [partition-layout.md](partition-layout.md)。第二引导安装会在 macOS 容器之后创建：

- 约 2.5 GB（2.5 GB 十进制，约 2.33 GiB）的 APFS 启动 stub 容器；
- 512 MiB 的 FAT32 EFI System Partition（ESP，后续由 EwokOS 使用）；
- 若安装包同时规划 8 GiB rootfs，还会预留/创建 p5 数据分区；若使用仅引导模式，则在 [macos-install.md](macos-install.md) 第 4 步之前确保已有 8 GiB 可用空间来创建 p5。

安装前检查 APFS 可缩容量和可用空间：

```bash
df -h /System/Volumes/Data
diskutil apfs resizeContainer disk0s2 limits
# 确认 macOS 容器可缩小，并为 macOS 自身保留至少约 2 GB 可用空间。
```

建议目标盘至少留出 **约 20 GiB** 可用空间（2.5 GB stub + 512 MiB ESP + 8 GiB rootfs + macOS 保留空间 + 下载/临时工作空间），并确保目标盘使用内部 `disk0`、4 KiB 逻辑块。

### 1.5 第二引导安装器

在 macOS 上使用 Gravity Installer（GUI 或本地终端 `--tui`；可从 Gravity Linux 官方安装页或项目发布获取，或使用与基线匹配的 `stage1` 安装包/自定义 catalog），要求安装器支持 `j773g`、macOS 26.5+/固件 26.6.2 校验和仅引导模式（`install_mode: uefi` / bootloader-only）。安装时选择**仅引导 / UEFI only / bootloader-only**，只创建启动 stub 与 ESP；若当前渠道未列出该模式，使用对应 `install_mode: uefi` 的 stage1 包，不要选择会写入完整系统镜像的桌面项。EwokOS 的内核、initramfs 与完整 rootfs 按后续文档单独写入。

终端模式必须在本机 Terminal 中运行（不能通过 SSH 代替，最终化需要本机 `/dev/tty` 与管理员密码交互）。

## 2. 安装过程

### 2.1 第一阶段：在正常 macOS 中创建启动 stub 与 ESP

1. 在目标 macOS 本地控制台启动 Gravity Installer，选择仅引导/UEFI-only（或对应 `install_mode: uefi` 的 stage1 安装包）。
2. 确认检测到的机型为 Mac mini M4（`j773g` / `Mac16,10`）、固件满足要求，并选择内部磁盘 `disk0` 的空闲/可缩小空间。
3. 设置启动卷名称（基线为 `EwokOS`）；检查安装计划只创建 APFS 启动 stub、Preboot/Recovery 配对记录和 512 MiB ESP，不覆盖现有 macOS APFS 系统卷与恢复分区。
4. 输入本地管理员（Volume Owner）短用户名和密码，确认安装。安装器会：
   - 创建 APFS 启动 stub 的 System/Data/Preboot/Recovery 卷；
   - 创建 FAT32 ESP；
   - 把 stage1 `m1n1` 启动对象写入 stub 内的 `Finish Installation.app/Contents/Resources/boot.bin`，并配置指向 ESP 的 chainload 参数（stage2 为 `/m1n1/boot.bin`）；
   - 恢复镜像与管理员恢复信息写入配对 Recovery；
   - 用 `bless` 将新 stub 设为默认启动卷，并把 `SystemVersion.plist` 隐藏为 `SystemVersion-disabled.plist`、保留 `.IAPhysicalMedia` 供 1TR 使用；
   - 同步并卸载新写入的分区，不自动重启（或提示关机）。
5. **在做完 1TR 最终化之前，不要把默认启动卷切回 macOS**。默认启动卷决定下一次长按电源键进入的是哪一份配对 Recovery；提前切换会导致 1TR 配对失败或启动选择器异常。

此时可以核对分区（不要改写不了解的分区）：

```bash
diskutil list
# 期望能看到：
# - 新的 APFS 启动 stub 容器（约 2.33 GiB，System 卷名 EwokOS）
# - 512 MiB FAT32 EFI 分区（后续挂载卷标为 EWOKOS）
# 原有 macOS APFS、Apple_APFS_ISC 和 Apple_APFS_Recovery 保持存在。
```

### 2.2 第二阶段：在配对 Recovery（1TR）中最终化

1. 完全关机，等待约 20 秒。
2. 持续按住电源键，直到出现 “Loading startup options”（Mac mini 可一直按住约 20 秒直到启动选择器出现）。
3. 在启动选择器中选择 **`EwokOS`**（不是 Options），进入该启动卷的配对 Recovery/1TR，并用本地管理员（Volume Owner）账户登录。
4. 正常情况下 Recovery 会启动启动 stub 内的 **Finish Installation** 应用，自动执行最终化：
   - 核对当前环境为 `one true recoveryOS` 且与目标卷组 `Paired`；
   - 执行 `bputil -nc -v <VGID>` 设置 permissive 启动安全策略（会修改该 Mac 的启动安全策略）；
   - 如系统使用外部/iSCPreboot 布局，合并目标 Preboot 的 `var` 认证记录；
   - 执行 `kmutil configure-boot` 注册 stage1 启动对象；
   - 恢复 `SystemVersion.plist`、把 `.IAPhysicalMedia` 改为 `IAPhysicalMedia-disabled.plist`，写入完成状态并重启。
5. 若 Recovery 没有自动打开最终化应用，打开 Recovery 顶栏的 Terminal 手动执行同等操作（**只应在确认处于配对 1TR 时执行**）：

```bash
# 先确认卷组 UUID（`diskutil apfs list` 或 `bputil -d` 输出里 Paired 的那一项）
diskutil apfs list
bputil -d -v <VGID>
# 期望包含：one true recoveryOS、Paired、Pairing Integrity: Valid
# 且尚无自定义 boot object

bputil -nc -v <VGID>

# 若 /System/Volumes/iSCPreboot/<VGID>/boot 存在，先把 Preboot 的 var 合并过去：
# diskutil mount <PREBOOT_UUID>
# cp -R "/Volumes/Preboot/<VGID>/var/." "/System/Volumes/iSCPreboot/<VGID>/var/"

kmutil configure-boot \
  -c "/Volumes/EwokOS/Finish Installation.app/Contents/Resources/boot.bin" \
  --raw --entry-point 2048 --lowest-virtual-address 0 -v "/Volumes/EwokOS"

mount -u -w "/Volumes/EwokOS"
mv -f "/Volumes/EwokOS/System/Library/CoreServices/SystemVersion-disabled.plist" \
      "/Volumes/EwokOS/System/Library/CoreServices/SystemVersion.plist"
mv "/Volumes/EwokOS/.IAPhysicalMedia" \
   "/Volumes/EwokOS/IAPhysicalMedia-disabled.plist"
sync
```

> 上面的命令会改变启动安全策略并注册自定义启动对象。正常安装应优先使用 Recovery 中自动/交互式的 Finish Installation 应用；手动命令只用于排障或确认状态。若 `bputil -d` 显示未配对或不是 1TR，不要继续执行。

### 2.3 重启并验证第二引导

1. 从 1TR 正常重启，回到启动选择器或 macOS。
2. 在正常 macOS 中挂载 ESP 核对 stage2 与后续 EwokOS 载荷位置：

```bash
diskutil mount /dev/disk0s4
ESP=$(diskutil info -plist /dev/disk0s4 | plutil -extract MountPoint raw -o - -)
echo "$ESP"
# 可选：统一卷标为 EWOKOS（第二引导安装器生成的初始卷标可能不同）
# diskutil rename /dev/disk0s4 EWOKOS
ls -l "$ESP/m1n1/boot.bin"
ls -l "$ESP/EFI/BOOT/BOOTAA64.EFI" "$ESP/EFI/EWOKOS/KERNEL.BIN" "$ESP/EFI/EWOKOS/INITRAMFS.IMG"
```

- `m1n1/boot.bin` 是第二引导的阶段二 U-Boot/EFI 入口，基线应存在；`EFI/BOOT/BOOTAA64.EFI` 与 `EFI/EWOKOS/*` 在完成 [macos-install.md](macos-install.md) 第 5 步后存在。
- 可以再次检查启动卷和策略（在 macOS/恢复环境）：

```bash
nvram -p | grep -E 'boot-volume|alt-boot-volume'
bputil -d -v <VGID>
# 期望：Paired、自定义启动对象已注册
```

完成第二引导后，按 [macos-install.md](macos-install.md) 构建并写入 EwokOS 8 GiB ext3 rootfs、部署 ESP 载荷并启动。

## 3. 常见问题

- **1TR 提示未配对 / 选择了错误的 Recovery**：确认第二阶段前没有把默认启动卷改回 macOS；从完全关机开始，长按电源键持续到启动选择器出现，再选择启动 stub 的名称（如 `EwokOS`）。不要在已经运行的启动选择器里改选其他系统来代替配对 Recovery。
- **找不到 Volume Owner**：在正常 macOS 中执行 `sudo diskutil apfs updatePreboot /`，并用 Volume Owner 管理员账户运行安装器。
- **固件版本不足**：先更新 macOS，确认 `/System/Volumes/iSCPreboot/SFR/current/SystemVersion.plist` 的 `ProductVersion >= 26.6.2`，再重新运行安装器。
- **安装器拒绝缩小 macOS**：检查是否有 Time Machine 本地快照、FileVault 转换或可用空间不足；不要用第三方工具绕过检查强行改写 APFS 系统卷。
- **`Finish Installation` 失败后**：不要在 stub 上反复重启或删除 `boot.bin`/启动标记；先回到正常 macOS 检查 `bputil -d`、ESP 中的 `m1n1/boot.bin` 和 `stage2.json`，再按安装器的修复流程处理。
