# Mac mini M4 分区布局

本文说明目标机 GPT 分区布局的核对方法与 EwokOS 所需分区。所有分区设备号均以目标机 `diskutil list` / `diskutil info` 实测为准，**不能假设固定 `disk0sN`**。

## 1. 实测基线（第二引导安装前）

| 项 | 实测值 |
|---|---|
| 机型 | `Mac16,10`（Mac mini M4），`target-type = J773g`，`board-id = 0x2a`，`chip-id = 0x8132` |
| 内存 / CPU | 16 GB 基线，10 核（4P + 6E） |
| 系统盘 | `/dev/disk0`，内部，251,000,193,024 B（251.0 GB），设备块 4096 B（4Kn） |
| disk0s1 | `Apple_APFS_ISC`，大小 524,288,000 B（500 MiB） |
| disk0s2 | `Apple_APFS` macOS 容器，大小 233,480,126,464 B（233.5 GB） |
| disk0s3 | `Apple_APFS_Recovery`，大小 5,368,664,064 B（5.4 GB） |

## 2. 目标机核对方法

```bash
sysctl -n hw.model
sysctl -n hw.targettype
diskutil list
diskutil info /dev/disk0
diskutil apfs list
diskutil apfs resizeContainer disk0s2 limits
```

需要确认：内部 NVMe 设备号（通常 `disk0`，按容量/分区表核对）、macOS APFS 容器可缩容范围、stub/ESP/rootfs/Recovery 的实际分区编号与容量。m1n1 直接安装还要求 **FileVault 已关闭**（`fdesetup status` 为 `FileVault is Off`）、无 Time Machine 本地快照。

## 3. 第二引导与 rootfs 完成后的分区角色

| 分区角色 | 类型/用途 | 处理 |
|---|---|---|
| iSCPreboot | Apple iSCPreboot（通常 `disk0s1`） | 保持原样，不修改 |
| macOS 容器 | Apple APFS（系统卷，通常 `disk0s2`） | 仅按需为 stub/ESP/rootfs 缩容 |
| 启动 stub | 2,499,805,184 B APFS System stub（卷名 `EwokOS`） | 由 stage1 创建，保留勿删 |
| EFI System Partition | FAT32，512 MiB，卷标 `EWOKOS_EFI` | EwokOS EFI 载荷与 m1n1 stage2 |
| rootfs | GPT `Linux Filesystem`，8,589,934,592 B（8 GiB），ext3 | EwokOS 持久 rootfs（分区创建时无文件系统） |
| Recovery | Apple APFS Recovery（约 5.4 GB） | 由原系统保留，不修改 |

基线机器完成后的实测偏移（仅供参考，设备号以现测为准）：

| 分区 | 起始偏移 | 大小 |
|---|---:|---:|
| 启动 stub | 234,004,439,040 B（LBA 457,039,920） | 2,499,805,184 B |
| ESP | 236,504,244,224 B（LBA 461,922,352） | 536,870,912 B |
| rootfs | 237,041,115,136 B（LBA 462,970,928） | 8,589,934,592 B |
| Recovery | 245,631,508,480 B（LBA 479,749,040） | 5,368,664,064 B |

**设备号动态性**：`diskutil` 分配的分区编号（`disk0sN`）在重启、重置、重建分区后可能变化，且新分区编号顺序不一定等于 LBA 顺序。脚本与操作应始终按分区类型/容量、APFS VGID/System UUID 与 ESP GPT UUID 动态定位。

## 4. 创建 8 GiB rootfs 分区

在 macOS 上创建 rootfs 分区时，`diskutil` 的 `8g` 是十进制 8,000,000,000 B，且会自动从请求空间里预留 128 MiB 的 `Apple_Boot` booter，不能直接得到 8 GiB（`8,589,934,592 B`）镜像所需空间。步骤如下（以 233,480,126,464 B 的 macOS 容器为例；实际请按 `diskutil apfs resizeContainer ... limits` 计算，并保留 macOS 自身可用空间）：

```bash
# 1) 释放 8 GiB + 128 MiB（示例：233,480,126,464 -> 224,755,974,144 B）
sudo diskutil apfs resizeContainer disk0s2 limits
sudo diskutil apfs resizeContainer disk0s2 224755974144

# 2) 在 macOS 容器后创建 GPT Linux Filesystem 未格式化分区：请求 8 GiB + 128 MiB
sudo diskutil addPartition disk0s2 \
  %0FC63DAF-8483-4772-8E79-3D69D8477DE4% %noformat% 8724152320

# 3) 删除 diskutil 自动生成的 128 MiB Apple_Boot booter（设备号以 diskutil list 为准）
diskutil list disk0
sudo diskutil eraseVolume free none <auto-booter-dev>

# 4) 核对 rootfs 分区精确为 8 GiB
diskutil info <rootfs-dev> | grep -E 'Device Identifier|Disk Size|Content'
```

结果应为 GPT `Linux Filesystem`、`8,589,934,592 Bytes`，位于 macOS 容器之后、stub 分区之前；初始无文件系统，后续按 `macos-install.md` 写入 ext3 镜像。**不要缩小或改写已有 APFS 系统卷/恢复分区**，也不要假设 rootfs 号固定（实测可能因重排变为不同 `disk0sN`）。

## 5. ESP 文件

```text
/EFI/BOOT/BOOTAA64.EFI        EwokOS UEFI 启动器
/EFI/EWOKOS/KERNEL.BIN        EwokOS 内核镜像
/EFI/EWOKOS/INITRAMFS.IMG     16 MiB ext3 最小 bootstrap
/m1n1/boot.bin                第二引导 stage2（m1n1/U-Boot，含 Ewok logo）
```

`/EFI/BOOT` 下其他原有引导文件保持原样，不要覆盖；覆盖前先备份。ESP 挂载点通过 `diskutil info -plist <esp-dev>` 的 `MountPoint` 获取，不使用固定卷标路径。

## 6. 持久 rootfs 文件系统参数

Ext3 特性要求：

```bash
mke2fs -t ext3 -b 4096 -I 128 -J size=4 -L ewokos-root ...
```

特性集合：`has_journal ext_attr resize_inode dir_index filetype sparse_super large_file`；不要启用 `64bit`、`metadata_csum` 等 ext4-only 特性；镜像内文件/目录归一化为 `uid=0, gid=0`。

启动流程：`kernel.conf` 的 `rootfs = nvme` → bootstrap 服务（`timerd`、`ramfsd /tmp`、`sessiond`、`ttyd`）→ `sdfsd -n /` 挂载 NVMe ext3 → `switchroot` → 持久根 `/etc/init.rd`。持久 rootfs 必须保留 `/tmp`（mode `1777`）；`make -C hardwares/apple/m4/skus/macmini desktop` 会自动创建并修正权限。