# 直接安装 m1n1 引导（Mac mini M4，J773g，无需 Linux）

本文描述不依赖 Gravity Linux 镜像的安装流程：创建 APFS 启动 stub、512 MiB ESP，写入并注册 m1n1 启动对象。EwokOS 内核/rootfs 之后按 [macos-install.md](macos-install.md) 写入 ESP/rootfs。实现工具位于 [`tools/m1n1-install/`](../tools/m1n1-install/README.md)。

## 1. 前置条件与引导链

- 运行中的 macOS **≥ 26.5**；
- 系统固件（`/System/Volumes/iSCPreboot/SFR/current/SystemVersion.plist` 的 `ProductVersion`）**≥ 27.2.1**；
- **FileVault 必须已关闭**（`fdesetup status` 显示 `FileVault is Off`）；安装器拒绝在 FileVault 开启或正在加密/解密转换时运行；
- 内置 `disk0` 为原始三分区布局（iSCPreboot / macOS APFS / Recovery），或保留 EwokOS ext3 rootfs 的四分区（iSCPreboot / macOS APFS / `Linux Filesystem` / Recovery）；无已有 stub/ESP；
- APFS 容器可缩容，连接 AC 电源，控制台已登录 Volume Owner；
- 通过 `sysctl -n hw.model`（期望 `Mac16,10`）、`ioreg` 的 `target-type`（期望 `J773g`）核对机型。

```text
iBoot
  -> APFS 启动 stub（Volume Group UUID = VGID）
       -> System 卷 Finish Installation.app/Contents/Resources/boot.bin
          （m1n1 stage1 + Graviton 变量 chainload=<ESP GPT UUID>;m1n1/boot.bin）
          -> ESP /m1n1/boot.bin（stage2 m1n1/U-Boot，含 apple,j773g 支持）
             -> ESP /EFI/BOOT/BOOTAA64.EFI（EwokOS UEFI 启动器）
                -> ESP /EFI/EWOKOS/KERNEL.BIN + INITRAMFS.IMG
```

stage1 创建：

- 约 2.5 GB（2,499,805,184 B）APFS 启动 stub 分区，卷组含 Data / System（卷名 `EwokOS`）/ Preboot / Recovery；
- 512 MiB（536,870,912 B）EFI System Partition，FAT32，卷标 **`EWOKOS_EFI`**（避免与 stub System 卷名 `EwokOS` 在 macOS `/Volumes` 大小写不敏感冲突并产生 `EWOKOS 1`）；
- 不创建 Linux/rootfs 分区；剩余空间留给后续 rootfs 分区（见 `partition-layout.md`）。

`diskutil` 分配的分区编号重启后可能变化；工具按 APFS VGID/System UUID 与 ESP GPT UUID 动态定位，不依赖保存的 `disk0sN`。

## 2. 准备资产（在 macOS 上）

工具目录：[`tools/m1n1-install/`](../tools/m1n1-install/README.md)

- `m1n1_helper.c`：APFS 卷 bootable 标记与 Recovery DMG 的 LZFSE/decmpfs 压缩辅助程序；
- `prepare_j773g_assets.py`：组装 `restore/`、`system/`、`base/` 资产，并按默认配置应用启动盘图标与 m1n1 logo；
- `ewokos_startup_disk.icns`：透明背景的 EwokOS 启动盘图标（默认 `--icon`）；
- `patch_m1n1_logo.py`：将 `docs/images/ewokos_boot_logo_inverted.png` 转为 256×256 + 128×128 RGBA（黑底合成）并替换 stage2 logo 区；
- `stage1_install.pl`：目标机 root 执行分区/stub 卷/ESP/restore/Recovery/m1n1 载荷写入，停在 `bless` 之前，支持 `--check`；
- `stage1_bless.sh`：目标机本地终端执行 `bless`（需 Volume Owner 密码）；
- `finish_1tr.sh`：配对 1TR Recovery 中执行 `bputil -nc` 与 `kmutil configure-boot` 注册 m1n1；
- `stage1_reset.pl`：重装前清理 stub/ESP；保留 EwokOS ext3 rootfs（若有）及其后空闲段，否则扩回 macOS 恢复三分区。

准备示例（使用本地缓存的 26.6.2 恢复资产时）：

```bash
clang -O2 -Wall -Wextra -mmacosx-version-min=15.0 \
  -o /tmp/m1n1_helper tools/m1n1-install/m1n1_helper.c -lcompression

python3 tools/m1n1-install/prepare_j773g_assets.py \
  --base-dir /path/to/apple-stub-26.6.2 \
  --recovery-dmg /path/to/Recovery-26.6.2.dmg \
  --recovery-sha <decoded-26.6.2-BaseSystem-sha256> \
  --stage1 /path/to/m1n1.bin \
  --stage2 /path/to/m1n1-boot.bin \
  --helper /tmp/m1n1_helper \
  --out /path/to/assets
# 可选覆盖：--icon tools/m1n1-install/ewokos_startup_disk.icns
#           --logo-png docs/images/ewokos_boot_logo_inverted.png
```

资产固定值：

- stage1 m1n1：`2d365ba416a76aa4ffbc78d27a5833c0a169c3ecab7ae8c37d835052ce073827`（Gravity CDN `/boot/m1n1.bin`）；
- stage2 基础镜像：`e03f8678355e8fdeb6d4906f526a30d25d9896b1d35ac0c7ce774f82aed20ac6`（多板型 m1n1，含 `apple,j773g` / `Mac mini J773g`，与 MacBook Pro J604 共用）；默认用新 EwokOS logo 替换 stage2 logo 区后输出 `base/m1n1-boot.bin`（`base/m1n1-boot-stage2-base.bin` 保留基础副本）；
- 启动盘图标：`tools/m1n1-install/ewokos_startup_disk.icns`（透明背景，SHA-256 `fc5bf44d2e7b90a63434c198684d5bcac39eb16ac8c8248957dc95771a0790e7`）；
- 解码 Recovery DMG：固定 26.6.2（25G83），SHA-256 经 `--recovery-sha` 传入并在准备时校验。**不要跟随宿主 macOS 升级 restore/Recovery 代次**：AGX initdata（`agx_boot_blobs.h`）源自 GravityLinux 26.6.2 GPU 固件，stub OS 固件若升到更新代次（如 27.2.1）将不再 ack initdata，GPU 初始化超时、2D/3D 回退 CPU。宿主 macOS 系统固件（SFR ≥27.2.1）只是安装工具运行前提，与 stub OS 固件代次无关；
- 缺失的 `j773g` 专属 restore 成员按 IPSW HTTP Range 只取所需文件，无需下载完整 IPSW。

把 `assets/` 目录复制到目标机（例如 `<assets_dir>`）。

## 3. 阶段一：创建 stub / ESP 并写入 m1n1

先只读检查：

```bash
sudo perl <assets_dir>/base/stage1_install.pl --check --assets <assets_dir>
```

检查通过后执行（一次性、不自动重试；默认工作目录 `$HOME/ewokos-m1n1-install`，可用 `--work` 覆盖）：

```bash
sudo perl <assets_dir>/base/stage1_install.pl --apply --assets <assets_dir>
```

脚本执行内容：

1. 原生三分区时缩容 macOS APFS 分区腾出空闲；保留 ext3 rootfs 的四分区时直接复用 `Linux Filesystem` 后的现有空闲段（不再缩容 macOS）。随后创建 2.5 GB APFS stub 分区并建立 Data/System/Preboot/Recovery 卷组；
2. 创建并格式化 512 MiB FAT32 ESP（卷标 `EWOKOS_EFI`）；
3. 写入 Preboot 的 `<VGID>/restore`（过滤后的 `BuildManifest.plist`、Bootability、`Firmware/Manifests/restore/macOS Customer`、j773g identity 固件与 `kernelcache.release.mac16g`，包含 identity Manifest 指定的 `Firmware/*.dmg.aea.trustcache` 与 `.root_hash`）；
4. 写入 stub System 卷文件（`PlatformSupport.plist`、`SystemVersion.plist`、`bootcaches.plist`、`.IAPhysicalMedia`、`.VolumeIcon.icns` 启动盘图标）；
5. 生成 `Finish Installation.app/Contents/Resources/boot.bin`（stage1 + `chosen.gravity,efi-system-partition=<ESP UUID>` + `chainload=<ESP UUID>;m1n1/boot.bin`，64 KiB 对齐）；
6. 复制 macOS `AdminUserRecoveryInfo.plist` 到 stub Preboot；
7. 生成 Recovery 卷的 `arm64eBaseSystem.dmg`（LZFSE + decmpfs 资源叉）；
8. 标记 System 卷 bootable、设置 FinderInfo；ESP 写入 `/m1n1/boot.bin`、`/EFI/EWOKOS/boot.bin`、`/EFI/EWOKOS/finish_1tr.sh` 与 `finish-1tr.env`；
9. 输出 `$HOME/ewokos-m1n1-install/stage1.env` 与 `state.json` 后卸载新卷；不修改默认启动卷、不修改安全策略、不重启。

## 4. 阶段二：本地设置默认启动卷（需 Volume Owner 密码）

必须在目标机**本地 Terminal 窗口**执行（需要 `/dev/tty` 输入密码；远程非交互 SSH 无法代填 Volume Owner 密码）：

```bash
sudo "$HOME/ewokos-m1n1-install/stage1_bless.sh"
```

脚本提示输入 Volume Owner 短用户名（默认当前登录用户）与密码，执行：

```text
bless --setBoot --device /dev/<System卷设备> --user <owner> --stdinpass
```

并核对 `nvram` 的 `boot-volume` 默认卷组等于 stub 的 VGID，然后把 System 卷上的 `SystemVersion.plist` 改名为 `SystemVersion-disabled.plist`（`.IAPhysicalMedia` 保持激活供 1TR 使用）。成功输出 `BLESS_OK`。

脚本在 `bless` 前会挂载 stub Preboot 卷，并检查 `System/restore` 软链目标存在；若缺少该链或 Preboot restore 的 trustcache/root_hash 文件，`bless` 会报 `Failed to install boot objects`。

## 5. 阶段三：配对 1TR Recovery 中注册 m1n1

bless 成功后，按以下**精确顺序**进入配对 1TR。顺序错误（未彻底关机、多次按电源键、漏掉卷选择/认证）会出现“macOS 需要重新安装”或 bootloop：

1. 完全关机（`sudo shutdown -h now`），**等待约 25 秒**确保彻底断电；
2. **按住电源键一次**开机（Mac mini 电源键在机身底部靠后左侧），不要多次按；
3. 看到 “Loading startup options…” 或转圈后松开；
4. 等待启动卷列表出现，选择 **EwokOS**；
5. 短暂出现 “macOS Recovery” 对话框：**若提示 “Select a volume to recover”，选择正常的 macOS 卷 → Next，并按提示用 macOS 凭据（短用户名 + 密码）认证**——这一步完成 Recovery 的个性化/配对；漏掉它会停在“macOS 需要重新安装”屏；
6. 随后出现 EwokOS installer 屏，`Finish Installation.app` 自动打开 Terminal 运行 `finish_1tr.sh`；若未自动弹出，在 Recovery 顶部菜单 **实用工具 → Terminal**，挂载 ESP 后手动执行：
   ```sh
   diskutil list                       # 找 EWOKOS_EFI 设备号
   diskutil mount <esp-dev>
   /Volumes/<ESP挂载点>/EFI/EWOKOS/finish_1tr.sh --check
   /Volumes/<ESP挂载点>/EFI/EWOKOS/finish_1tr.sh --apply   # 确认输 y/yes，取消输 n/no
   ```
   `--apply` 执行：
   - 校验 `bputil -d -v <VGID>` 为 `one true recoveryOS` + `Paired` + `Pairing Integrity: Valid`；
   - 手动运行时先询问确认（`y/yes` 继续、`n/no` 取消、其它输入重新询问）；`--yes` 自动跳过确认；
   - 如 policy 非 permissive / Kernel CTRR 未关闭，执行 `bputil -nc -v <VGID>`（失败可重试，最多 5 次）；
   - 外部 iSCPreboot 布局时合并 Preboot `var` 认证记录；
   - `kmutil configure-boot -c <boot.bin> --raw --entry-point 2048 --lowest-virtual-address 0 -v <System卷>`；
   - 恢复 `SystemVersion.plist`，把 `.IAPhysicalMedia` 改名为 `IAPhysicalMedia-disabled.plist`，写入 `finish-attempt.txt`；
   - 不自动重启；成功输出 `FINISH_OK`。
7. 重启后启动链进入 EwokOS（若尚未部署 EwokOS EFI 载荷，按 `macos-install.md` 部署）。

> 排障：出现“macOS 需要重新安装”或 bootloop 即上述顺序未正确执行——彻底关机（等 25 秒）后重试，确保第 5 步选 macOS 卷并认证。**macOS 27 的 System Settings 会缓存 bootability 状态**：stage1 标记 bootable 后若启动选择器看不到 EwokOS，先正常重启一次 macOS 再长按电源键（Asahi 的 “Fix macOS 27 boot picker compatibility” 即 `fsctl` 置 bootable 后重启刷新缓存）。

## 6. 重装 / 清理 stub 与 ESP

若需重新从零验证安装流程，不要让 `stage1_install.pl` 直接覆盖已有 stub/ESP（它只接受三分区或保留 rootfs 的四分区，且拒绝复用已存在的工作目录）；先在 macOS 本地 Terminal 执行：

```bash
sudo perl <assets_dir>/base/stage1_reset.pl --check
sudo perl <assets_dir>/base/stage1_reset.pl --apply
```

`--apply`（要求正常 macOS、本地 `/dev/tty`、Volume Owner 密码；密码输错可重输，最多 5 次）：

1. 若自定义启动对象已注册（`bputil` 的 `(coih):` 非 absent）默认拒绝继续，需显式设 `EWOKOS_ALLOW_RESET_REGISTERED=1` 才放行；分区身份不匹配则拒绝；
2. 用 `bless --setBoot --device <macOS System 卷>` 把默认启动卷改回 macOS，并校验 `nvram boot-volume` 末段为 macOS VGID；
3. 按 state 的 System UUID/VGID 在当前 `diskutil apfs list` 重新定位 stub 物理分区（不信任保存的 disk0sN），卸载 stub 卷与 ESP，`diskutil apfs deleteContainer <当前stub分区>` 删除 stub，按 ESP GPT UUID 定位并释放 ESP；
4. 无 ext3 rootfs 时 `diskutil apfs resizeContainer <macOS APFS 分区> 0` 扩回三分区；保留 `Linux Filesystem` 时保留该分区及其后空闲段（四分区），供 `stage1_install.pl` 直接复用；
5. 将旧工作目录改名为 `$HOME/ewokos-m1n1-install.bak-<时间戳>`（保留 state/backup 审计），成功后输出 `RESET_OK`。

> 若脚本报 custom boot object 已注册或分区布局不匹配，不要强行删分区；先人工核对 `diskutil list`、`bputil -d -v <VGID>` 与 `backup/`。

## 7. 验证与排障

- `stage1_install.pl --check`：`STAGE1_CHECK_OK`；
- `stage1_bless.sh`：`BLESS_OK`，`nvram -p` 的 `boot-volume` 末段为 stub VGID；
- 1TR：`finish_1tr.sh --check` 输出 `CHECK_OK`；`--apply` 输出 `FINISH_OK` 后 `bputil -d -v <VGID>` 出现 `(coih):` 非 absent；
- stage1 中途失败：密码/`bputil` 交互可原地重试，分区等破坏性操作不自动回滚，保留 `state.json`、`backup/` 与 `lock`；先检查 `diskutil list`、`diskutil apfs list` 再分析，勿删除未知分区；
- GPU 验证：EwokOS 起来后设备树 `gpu` 节点 `apple,firmware-build` 应为 `mBoot-18000.161.10`（compat 26.6.2），AGX 日志出现 `init ready`；若 `initdata ready timeout` 且 `apple,firmware-build` 为更新代次（如 `mBoot-20457.41.3`），说明 stub 用了不匹配的 restore 代次，按第 6 节重置后用 26.6.2 资产重装；
- `bless` 报 `Bootability failed ... Failed to install boot objects`（ENOENT）：检查 stub Preboot 是否已挂载、`System/restore` 软链目标是否存在，以及 restore 中是否存在 identity Manifest 指定的 `Firmware/*.dmg.aea.trustcache` 与 `.root_hash`；
- Recovery 中缺少 `/usr/bin/shasum`：1TR Recovery 提供 `/sbin/sha256sum`；`finish_1tr.sh` 优先使用 `/sbin/sha256sum` 并兼容 `shasum`；
- `finish_1tr.sh` 报 `Not in 1TR` / `Recovery is not paired`：确认从关机状态长按电源键进入启动选择器并选择 `EwokOS`，且 `stage1_bless.sh` 已成功设置默认卷组；
- `Finish Installation.app` 未自动启动：手动打开 Recovery Terminal 执行 ESP 上的 `finish_1tr.sh`；
- ESP 挂载名冲突：旧介质卷标若为 `EWOKOS`，可能与 stub 卷名 `EwokOS` 冲突挂成 `/Volumes/EWOKOS 1`；始终用 `diskutil info -plist <dev>` 的 `MountPoint` 定位。