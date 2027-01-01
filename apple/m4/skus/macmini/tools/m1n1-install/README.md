# m1n1-install（Mac mini M4 / J773g，无 Linux）

本目录是直接安装 m1n1 引导的板级工具集，不依赖 Gravity Linux 镜像/rootfs；只创建 APFS 启动 stub、512 MiB ESP 并注册 m1n1 启动对象。流程说明见 [`../../docs/bootloader-install.md`](../../docs/bootloader-install.md)。

## 文件

| 文件 | 作用 |
|---|---|
| `prepare_j773g_assets.py` | 在 macOS 上组装 j773g 资产包（`restore/`、`system/`、`base/`），默认使用新启动盘图标并用 `ewokos_boot_logo_inverted.png` 替换 stage2 m1n1 logo，只从 Apple 26.6.2 IPSW 按 Range 拉取缺失的 j773g 成员 |
| `ewokos_startup_disk.icns` | 透明背景 EwokOS 启动盘 `.VolumeIcon.icns`（源图 `docs/images/ewokos_startup_disk_icon.png`，含 16…1024 全尺寸） |
| `patch_m1n1_logo.py` | 将 PNG（黑底合成）转为 m1n1 `m1n1_logo_256128` 256×256 + 128×128 RGBA，替换 stage2 `/m1n1/boot.bin` logo 区（保持后续 FDT 偏移不变） |
| `m1n1_helper.c` | 目标机辅助程序：标记 APFS System 卷 bootable；将解码 Recovery DMG 做 LZFSE/decmpfs 压缩写入 Recovery 卷 |
| `stage1_install.pl` | 目标机 root 执行：分区/stub 卷/ESP/restore/Recovery/m1n1 载荷写入，停在 `bless` 之前；支持 `--check` 只读检查；默认工作目录 `$HOME/ewokos-m1n1-install`。兼容两种布局：原生三分区（缩容 macOS 腾位）与保留 EwokOS ext3 rootfs 的四分区（直接复用 `Linux Filesystem` 后的空闲段重建 stub+ESP，不再缩容 macOS） |
| `stage1_bless.sh` | 目标机本地终端执行：输入 Volume Owner 密码，挂载 stub Preboot 后 `bless --setBoot` 并隐藏 `SystemVersion.plist` |
| `stage1_reset.pl` | 目标机本地 macOS root 执行：按 System UUID/VGID 与 ESP GPT UUID 重新定位（不信任旧 disk0sN，UUID 大小写不敏感），恢复 macOS 默认启动卷，删除 stub 容器与 ESP；若盘上保留 EwokOS ext3 rootfs（`Linux Filesystem`）则保留该分区及其后空闲段（四分区），否则扩回 macOS 容器恢复三分区；归档旧工作目录。Volume Owner 密码输错可重输（最多 5 次） |
| `finish_1tr.sh` | 配对 1TR Recovery 中执行：`bputil -nc` + `kmutil configure-boot` 注册 m1n1，恢复标记，不自动重启；手动确认接受 `y/yes`（确认）`n/no`（取消），其它输入重新询问；`bputil -nc` 失败可重试 |

## 使用摘要

```bash
# 1) 本地 macOS 编译 helper
clang -O2 -Wall -Wextra -mmacosx-version-min=15.0 \
  -o /tmp/m1n1_helper m1n1_helper.c -lcompression

# 2) 本地组装资产包（把 /path/... 换成本机缓存路径）
python3 prepare_j773g_assets.py \
  --base-dir /path/to/apple-stub-26.6.2 \
  --recovery-dmg /path/to/Recovery-26.6.2.dmg \
  --recovery-sha <decoded-26.6.2-BaseSystem-sha256> \
  --stage1 /path/to/m1n1.bin \
  --stage2 /path/to/m1n1-boot.bin \
  --helper /tmp/m1n1_helper \
  --out /path/to/assets
# 默认 --icon tools/m1n1-install/ewokos_startup_disk.icns
# 默认 --logo-png docs/images/ewokos_boot_logo_inverted.png
# 单独重打 stage2 logo：
# python3 patch_m1n1_logo.py --stage2 /path/to/m1n1-boot.bin --out /path/to/m1n1-boot-logo.bin

# 3) 资产复制到目标机后（目标机 macOS >=26.5、固件 >=27.2.1，FileVault 已关闭）
sudo perl <assets>/base/stage1_install.pl --check --assets <assets>
sudo perl <assets>/base/stage1_install.pl --apply --assets <assets>
# 4) 目标机本地 Terminal（需 /dev/tty + Volume Owner 密码）
sudo "$HOME/ewokos-m1n1-install/stage1_bless.sh"
# 5) 关机 -> 长按电源键 -> 选 EwokOS 进入配对 1TR（ESP FAT 卷标为 EWOKOS_EFI，避免与 stub 卷名冲突）
#    在 Recovery Terminal 执行 ESP 上的 EFI/EWOKOS/finish_1tr.sh --check / --apply
# 重装前清理（本地 macOS Terminal，需 Volume Owner 密码）：
sudo perl <assets>/base/stage1_reset.pl --check
sudo perl <assets>/base/stage1_reset.pl --apply
```

密码与 `bputil -nc` 等交互失败可原地重试（最多 5 次）；分区等破坏性操作不自动回滚，失败时保留 `$HOME/ewokos-m1n1-install/state.json`、`backup/` 与 `lock`。`stage1_reset.pl` 对已注册 custom boot object 的 VGID 默认拒绝自动重置，需显式设 `EWOKOS_ALLOW_RESET_REGISTERED=1` 才放行。

Recovery 1TR 中只有 `/sbin/sha256sum`（无 `/usr/bin/shasum`），`finish_1tr.sh` 已按此适配。

`stage1_bless.sh` 执行 `bless` 前必须挂载 stub Preboot 卷，且 Preboot restore 中必须包含 j773g identity Manifest 指定的 `Firmware/*.dmg.aea.trustcache` 与 `Firmware/*.dmg.aea.root_hash`（`prepare_j773g_assets.py` 已包含）。

stage2 `/m1n1/boot.bin` 为多板型 m1n1（含 `apple,j773g` / `Mac mini J773g` 设备树），与 MacBook Pro J604 共用同一基础镜像；stage1 为 Gravity CDN `m1n1.bin`。

**restore/Recovery 资产固定为 26.6.2（25G83），不要跟随宿主 macOS 升级。** stub 的 OS 固件代次由 restore  bundle 决定，EwokOS 经设备树 `gpu` 节点 `apple,firmware-build` 读到它；AGX initdata（`agx_boot_blobs.h`）由 GravityLinux **26.6.2** GPU 固件生成，若 stub 升到更新代次（如 27.2.1 / `mBoot-20457.41.3`），固件不再 ack initdata 发布，GPU 初始化超时、2D/3D 全回 CPU（表现为大面积透明/毛玻璃卡顿）。宿主 macOS 的系统固件（SFR，`≥27.2.1`）是另一回事，仅作为安装工具的运行前提，与 stub OS 固件代次无关。