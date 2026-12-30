# Mac mini M4 分区布局

目标机内部 NVMe 为 GPT 分区表。以下为基线机器实测布局（容量以 512 字节扇区/系统报告换算，偏移为字节偏移）：

| 分区 | 起始偏移 | 大小 | 类型/用途 | 基线处理 |
|---|---:|---:|---|---|
| 磁盘 | — | 251,000,193,024 B（245,117,376 KiB） | 内部 NVMe | — |
| p1 | 24,576 B（LBA 48） | 524,288,000 B（500 MiB） | Apple iSCPreboot | 保持原样，不修改 |
| p2 | 524,312,576 B（LBA 1,024,048） | 233,480,126,464 B（217.45 GiB） | Apple APFS（macOS 系统卷） | 保持原样，不修改 |
| p3 | 234,004,439,040 B（LBA 457,039,920） | 2,499,805,184 B（2.33 GiB） | APFS 启动 stub（第二引导 System 卷，基线卷名 `EwokOS`） | 由第二引导安装创建，保留，勿删除 |
| p4 | 236,504,244,224 B（LBA 461,922,352） | 536,870,912 B（512 MiB） | EFI System Partition，FAT32，卷标 `EWOKOS` | EwokOS EFI 载荷 |
| p5 | 237,041,115,136 B（LBA 462,970,928） | 8,589,934,592 B（8 GiB） | 数据分区（ext3，卷标 `ewokos-root`） | EwokOS 持久 rootfs |
| p6 | 245,631,508,480 B（LBA 479,749,040） | 5,368,664,064 B（5 GiB） | Apple Recovery | 保持原样，不修改 |

> macOS 下具体设备号由 `diskutil list` 确认；内部磁盘通常显示为 `/dev/disk0`，但不要仅凭设备号假设，写入前按容量和分区顺序核对 `disk0s4`（ESP）与 `disk0s5`（8 GiB rootfs）。

## ESP（p4 / 512 MiB FAT32，卷标 `EWOKOS`）

p3 的 APFS 启动 stub 与 p4 ESP 由 [bootloader-install.md](bootloader-install.md) 描述的第二引导安装创建；p3 通过配对 Recovery/1TR 注册 m1n1 启动对象，运行时从 ESP 加载 stage2 `/m1n1/boot.bin`。

基线启动所需文件：

```text
/EFI/BOOT/BOOTAA64.EFI        EwokOS UEFI 启动器（由第二引导 UEFI 环境加载）
/EFI/EWOKOS/KERNEL.BIN        EwokOS 内核镜像
/EFI/EWOKOS/INITRAMFS.IMG     16 MiB ext3 最小 bootstrap
/m1n1/boot.bin                第二引导 stage2（m1n1/U-Boot）
```

启动器默认直接进入 EwokOS；`/EFI/BOOT` 下其他原有引导文件保持原样，不要覆盖。

## 持久 rootfs（p5 / 8 GiB ext3，卷标 `ewokos-root`）

EwokOS 的 ext3 读取器对文件系统特性有范围要求，镜像必须使用以下参数制作：

```bash
mke2fs -t ext3 -b 4096 -I 128 -J size=4 -L ewokos-root ...
```

对应特性集合：`has_journal ext_attr resize_inode dir_index filetype sparse_super large_file`。不要启用 `64bit`、`metadata_csum` 或其他 ext4-only 特性；镜像内所有文件与目录归一化为 `uid=0, gid=0`。

挂载与根切换由 bootstrap 完成：

1. 内核/userspace init 读取 `/etc/kernel/kernel.conf` 中的 `rootfs = nvme`；
2. `initramfs` 启动最小服务（`timerd`、`ramfsd /tmp`、`sessiond`、`ttyd`）；
3. `sdfsd -n /` 探测并挂载 NVMe 上的 ext3 rootfs；
4. `switchroot` 将启动根移到 `/boot` 并执行持久根中的 `/etc/init.rd`。

持久 rootfs 必须保留 `/tmp`（mode `1777`）：`ramfsd /tmp` 依赖这个挂载点，缺失会导致显示服务退出、桌面黑屏。`make -C hardwares/apple/m4/skus/macmini desktop` 会自动创建并修正权限。

## 基线资源占用

当前基线 rootfs 约 476 个目录项/文件（331 个文件、146 个目录），内容约 58 MiB，8 GiB 分区中 macOS 可直接创建等尺寸 ext3 镜像写入。bootstrap initramfs 固定为 16 MiB，仅包含启动链最小集合（20 个文件）。
