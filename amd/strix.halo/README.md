# EwokOS x86 移植 (BIOS + UEFI)

本目标支持 **BIOS 与 UEFI 双固件路径**启动, 同一块磁盘镜像两种方式均可引导;
除传统 `-M pc`(legacy IDE) 外, 也支持 **`-M q35`**(无 legacy IDE, 根盘经
AHCI DMA 读取)。

## 启动流程

```
BIOS(SeaBIOS) 路径                          UEFI(OVMF) 路径
─────────────────                           ─────────────────
MBR 引导扇区 boot/bios_boot.S               \EFI\BOOT\BOOTX64.EFI (boot/uefi/)
  INT 13h 逐段读内核裸镜像                     EFI SimpleFileSystem 读 \KERNEL.ELF
  复制到物理 0x100000                          按 p_paddr 放置(0x100000 被固件
  校验入口 MAGIC                               占用时先暂存, ExitBootServices
  跳入 arch/x64/boot.S __entry                 后再拷回 0x100000, 同 Linux EFI stub)
        │                                     收集 EFI 内存映射 + GOP framebuffer
        │                                       → bootinfo (rdi 传入)
        │                                     跳 boot.S 的 uefi_entry (64 位)
        ▼                                          │
   长模式初始化(boot_pml4: 恒等 0-1GB + 0x80000000→0x100000 2MB)
        │   UEFI 路径把 bootinfo 指针存入 x86_uefi_bootinfo
        ▼
   x86_runtime_init → bsp/start.c → _kernel_entry_c
        │
   hw_info: UEFI 引导时解析 bootinfo(EFI 内存图 → 内存大小, GOP → fb),
            并做 PCI 探测缓存 AHCI ABAR(供内核 AHCI 引导路径)
        ▼
   sd_init: legacy ATA PIO(0x1F0, pc 机型)优先, 失败回退内核 AHCI(q35/现代 x86)
        ▼
   loadinit 读 /sbin/init → init 起 core/vfsd/sdfsd → init.rd 起各驱动 → login
```

两种固件共用同一份 `kernel.elf` 与同一块磁盘; UEFI stub 通过内核 ELF 的
`.symtab` 定位 `uefi_header/uefi_entry` 符号(boot.S 中保留 4 深队列无关,
见 `boot/uefi/main.c`)。

## initramfs → switchroot → NVMe rootfs (真机启动流程)

Strix Halo 真机默认改为两阶段启动: bootstrap initramfs 只负责挂载持久 NVMe
rootfs 并 `switchroot`, 完整系统放在 `/dev/nvme0n1p2` ext3 分区 (`/mnt/ewokos`).

```
GRUB multiboot2 / UEFI stub
  -> KERNEL.ELF + ROOTFS.IMG (= system/initramfs.img, 16MB bootstrap)
  -> kernel: platform_data.rd = initramfs; boot_storage=RAMDISK
  -> /sbin/init: bsp_init_has_bootfs()=1 -> sdfsd -b / (bsp_bootfs_map(pd->rd))
  -> /etc/kernel/kernel.conf: rootfs = nvme
  -> sdfsd -n / (NVMe 首个 ext3 分区, GPT 扫描)
  -> switchroot: bootfs 移到 /boot, /dev 挂载迁到新 root
  -> 持久 rootfs /etc/init.rd: logd/display/network/sshd...
```

关键实现与修复:

- `kernel/bsp/hw_info_arch.c`: multiboot2 的 initrd 若落在 0x20000000 (512MB)
  以下, 启动早期固定页表/kmalloc bootstrap 区会随内存规模增长覆盖它 (16MB
  bootstrap 曾被 GRUB 放在 24MB); 改为统一重定位到 512MB, 并修正 type6 mmap
  只扫描前 64 项、type4 basic-meminfo 把 `mem_top` 改小导致重定位失效的问题。
- `system/libs/bsp/src/bsp_bootfs.c` / `bsp_init.c`: `bsp_bootfs_map()` 映射
  `x86_platform_data.rd` 并提供只读 ext3 块回调; `bsp_init_has_bootfs()` 按 rd
  是否存在返回; `bsp_sd.c` 不再把 boot ramdisk 当可写根盘。
- `system/basic/sys/init/init.c`: bootfs 挂载后 `_ramfs_ready=1`, 之后所有
  `run_before_vfs` 走 VFS `proc_exec`, 避免子进程 `read_fs -> bsp_sd_init`
  在 `sdfsd -n` 已持有 NVMe 控制器时再次复位控制器; `start_usb_host()` 检测
  root 的 `init.rd` 已启动 `usbhostd` (Strix 挂 `/dev/hid0`) 时跳过重复启动。
- `system/basic/sys/rootfs/sdfsd.c`: NVMe 根描述符为 `rootfs:nvme`;
  `nvmefsd` 检测该根后拒绝二次 claim NVMe (`/mnt/nvme` 数据盘守护在 xwin
  profile 中默认不启动), 并修复 `nvmefsd` unlink 未剥挂载前缀导致删除失败。
- `system/libs/bsp/src/nvme.c`: NVM HCD 的 admin/IO 队列与共享 DMA 缓冲加互斥
  串行化, 适配 `sdfsd -n` 多线程并发读 (原先出现 `io completion cid=... expected`).
- `system/etc/xwin/init.ramfs.rd`: bootstrap 阶段不启动守护 (Strix 无串口,
  避免 bootstrap daemon 阻塞 rootfs 选择); 完整守护由 NVMe root `/etc/init.rd`
  启动。`kernel.conf` 增加 `rootfs = nvme`。
- 构建: `hardwares/amd/strix.halo/system/` 下 `make initramfs` (调用
  `tools/mkinitramfs.sh`, 16MB ext3 bootstrap, 含 init/core/vfsd/sdfsd/
  switchroot/sessiond/ipcserv/shell/login/session/bgrun/timerd/piped/ramfsd/
  nulld/config); 完整 rootfs 仍用 `root_x86.img` (`ROOTFS_MB=256`) 写入 p2。
- 部署: `tools/install-grub.sh` 将 `system/initramfs.img` 复制为 ESP
  `\EFI\ewokos\ROOTFS.IMG` (UEFI stub 与 GRUB multiboot2 共用), `--format`
  仍把 `root_x86.img` 铺到 p2。

真机验证 (2026-12-18, 16GB aimax):

- 干净内核 `d8be7b3e...` + bootstrap `8225f08b...` + 完整 rootfs p2
  (`331264ae...`, 写入后 `resize2fs` 到 32GB, 保留 UUID 供 Linux fstab)。
- `df` 显示 `/sbin/sdfsd` 145M 挂 `/`, bootstrap 3M 挂 `/boot`; 首次及二次
  冷启均正常进入完整 X/网络/SSH (`ps` 含 net/netd/sshd/xserverd, 无重复 NVMe
  init, 无 nvmefsd 数据盘进程)。
- NVMe root 读写/删除: `/nvme-rw-test` 复制 `/etc/init.rd` md5 一致
  (`7a0ab087...`), `rm /nvme-del-test` 成功; 重启回 Linux 后
  `/mnt/ewokos/nvme-rw-test` md5 一致且测试文件已清理, 证持久化与 FLUSH 正常。
- QEMU (2GB/4GB/8GB) 亦回归 GRUB multiboot2 与 UEFI stub 两条引导路径。

- 启动耗时优化 (2026-12-18): 用 `/bin/bt` 在 `init.rd` 各阶段打单调毫秒标记
  (kernel_tic_ms) 定位, 原启动到桌面阶段 ~19-30s, 三个热点及修复:
  1. `g2dd` 初始化 8.5-16s: GPU 固件原先用 256 字节无缓冲 `fread` 逐块读并逐字节
     写 NOCACHE VRAM; 改为 64KB POSIX `read` + 32 位 VRAM 写; 同时 KIQ
     SET_RESOURCES 的 scratch fence 在该固件上稳定不返回 (README 已记录非致命),
     原 4x2s 重试白等 8s, 缩为 2x100ms. g2dd 启动降到 ~1.0s.
  2. `fbdisplayd` 1.9s: displayd 对新 4K `SHM_NOCACHE` 画布做 33MB CPU memset 及
     整屏 CPU 渐变; 改为 g2d `clean` 清屏 + 大画布渐变走 GPU 分带填充, 降到 0.15s.
  3. `init.rd` 中约 14 次 `splash -m` 每步 ~1.2s (累计 ~17s): splashd 每次重绘整屏
     4K NOCACHE 背景; 改为首次绘制并缓存背景, 后续仅清除/重画进度条与消息小矩形,
     每步降到 ~20ms.
  优化后 `init.rd` 从 341ms 推进到 3.7s 完成全部守护与 xsession 启动 (USB 枚举
  ~1.1s 为剩余最大项); 改动: `bsp_amdgpu_gpu.c`、`graph_ex.c`、`displayd.c`、
  `splashd.c`.
- NVMe 吞吐优化 (2026-12-18): 真机实测原读 22-29 MB/s、写 43 MB/s, 根因是
  每 64 次轮询就 usleep(500) (EwokOS >200us 会按 1ms tick park), 普通
  read/write 只走单条 4KB 命令, 且批量 bounce 用了 uncached dma_alloc.
  改为约 200us busy-poll 后才让出、IOQ=64 / 批量 32、32 页 cached bounce
  后, 真机读约 480-540 MB/s、32MB 写约 672 MB/s (首次冷读 ~208 MB/s);
  注意 rootfs 守护进程是 bootstrap initramfs 里的 `/sbin/sdfsd`, 更新驱动
  必须同时重打 `system/initramfs.img`, 仅替换 NVMe 分区上的 `/sbin/sdfsd`
  不会改变已启动的 rootfs 服务.

## 构建 & 运行

```bash
# 内核 + 磁盘(含 ESP/根文件系统)
cd machines/x86/kernel && make

# 用户态(rootfs)
cd machines/x86/system && make basic && make sd

cd machines/x86/kernel
make run            # BIOS (SeaBIOS), -M pc, legacy IDE
make run-uefi       # UEFI (OVMF),  -M pc, legacy IDE
make run-q35        # BIOS, -M q35, AHCI 根盘
make run-uefi-q35   # UEFI, -M q35, AHCI 根盘
make run-xhci       # BIOS, -M pc, qemu-xhci 键鼠(无 UHCI), 验证 xHCI HCD
make debug / debug-uefi   # gdb (tcp::26000)
```

- OVMF 固件默认取 `/opt/homebrew/share/qemu/edk2-x86_64-code.fd`(可用 `OVMF=` 覆盖)。
- 磁盘布局(`boot/mkboot.py hdd`): 扇区 0 = MBR(引导代码 + p1: FAT32 ESP(0x0C)
  + p2: ext3 rootfs(0x83)); 扇区 1 起为内核裸镜像(BIOS 路径); ESP 位于 1MB 处,
  内含 `BOOTX64.EFI` 与 `KERNEL.ELF`。**ext3 分区必须放在分区表最后一个非空项**,
  内核按此定位 rootfs(`get_rootfs_entry`)。
- 附加存储设备验证: 运行时追加
  `-device ahci,id=ahci0 -drive id=dsata,file=...,if=none -device ide-hd,drive=dsata,bus=ahci0.0`
  与/或 `-device nvme,serial=ewok0 -drive id=dnvme,file=...,if=none`(配合
  `-device nvme-ns,bus=nv0,drive=dnvme`)。

## ISO 启动镜像 (Ventoy / CDROM)

```bash
cd machines/x86/system && make basic && make sd-iso   # 128MB 精简 rootfs
cd machines/x86/kernel && make iso                    # 生成 ewokos.iso
make run-iso          # BIOS (SeaBIOS): El Torito no-emulation, 仅内核日志
make run-iso-uefi     # UEFI (OVMF): 内核 + 内存盘 rootfs, 完整启动到登录
```

- ISO 布局(`boot/mkboot.py iso`, 无需 xorriso/genisoimage): 扇区 0 = MBR(内核
  起始 LBA 经 "EWOK" 补丁槽指向文件区 KERNEL.IMG, U 盘 dd/GRUB chainload 可引导);
  PVD@16 + El Torito 引导目录@19: BIOS 默认入口 = **无仿真**(装载 `boot/cd_stage1`
  2KB + 扁平内核到 0x7C00, stage1 在 PM 下把内核搬到 0x100000, 与 Linux live ISO
  同款); EFI 入口 = 无仿真 FAT ESP 镜像(仅 BOOTX64.EFI); ISO9660 根目录含
  `KERNEL.IMG;1`/`KERNEL.ELF;1`/`ROOTFS.IMG;1`。
- UEFI 引导时 `BOOTX64.EFI` 在 ExitBootServices 前把 `ROOTFS.IMG` 拷入 RAM
  (≤512MB 物理地址上限), 经 bootinfo v3 传给内核; 内核 `bsp/sd.c` 与用户态
  `bsp_sd.c` 各自提供 ramdisk 后端(sdfsd 照常挂载, 写落 RAM 重启即失)。
  文件优先经 SimpleFileSystem 读取, 找不到时回退到 BlockIo 直读 ISO9660
  (Ventoy UEFI 不一定给 ISO 挂文件系统)。
- **出档时 `KERNEL.ELF` 不能 strip**: stub 先在 `.symtab` 里找 `uefi_header`
  符号, 兜底找名为 `.uefi` 的 section header —— 而链接脚本把 `.uefi` 输入段并进了
  `.init`, 所以兜底路径对 strip 过的内核同样无效, 结果是
  `FATAL: uefi entry not found` 直接停机(QEMU 已实测: strip 版失败,
  未 strip 的 `kernel/kernel.elf` 正常进登录)。`tools/install-esp.sh` 从
  `$HOME/ewokos/dist` 取件, 组装 dist 时请直接拷贝未 strip 的 `kernel.elf`。
- BIOS(Legacy) 引导只到内核日志: 无仿真装载的只有内核, 无 rootfs, 预期为
  `sd init` 失败(ATA/AHCI/NVMe 全空)后 `loading init [failed!]` 停机, 属正常。
- 真机加固(相对 QEMU 的差异, 已在仿真中验证):
  - BIOS 对 no-emulation 的装载量实现不一 (规范只保证装载 loader 本身,
    ISOLINUX 同样只信任 2KB): `cd_stage1` 装载后校验内核入口魔数, 缺失
    (真机 BIOS 截断) 时经 INT13h CD 扩展读自行装载 (2KB LBA 由 mkboot
    补丁进 stage1 的 "1CDK" 槽); PM 搬运后二次校验可拦截 A20 失效。
  - INT15h E820 捕获 (cd_stage1, BIOS-CD 路径): 内核按真实内存上限工作,
    小内存机器不再误用 512MB 默认值; 注意 BIOS 硬盘/USB 路径 (bios_boot.S
    预算不足) 仍为 512MB 假设。SeaBIOS 不推进 E820 的 DI, 捕获代码自带
    24B 步长转存。
  - UEFI: ROOTFS.IMG 分配强制 2MB 对齐 (内核 2MB 大页窗口要求,
    `_rd_ptr` 另有非对齐兜底); bootinfo 上报的 GOP fb 区间 (真机固件可能给
    <0x80000000 的帧缓冲) 由 `mem_map` 按 CAP_FRAME 权限放行。
  - 内核内存布局按 E820 总量取整: `ALLOCABLE_PAGE_DIR_SIZE` 页对齐
    (非规整内存容量如 255MB 曾导致 kmalloc 基址跨页 Panic)。
- 真机差异已处理: x2APIC 交接 (每核 x86_lapic_mode_fixup 按 SDM 降回
  xAPIC, MADT type 9 条目解析, ID>255 跳过); 24bpp GOP 帧缓冲
  (fbdisplayd blt24); X 会话早于 displayd 就绪时 `random_to(0)` 除零
  崩溃 (basic_math 防护); GOP-only 机器 (GPD 等 UEFI-only 设备) 内核
  控制台 —— vgacon 新增 GOP 帧缓冲后端 (8x16 点阵字体, 高分屏 2x,
  X86_FB_VA 2MB 大页窗口, PDPT[2] 共享), bootinfo 上报的 fb 是唯一
  可见输出; fb_pitch 修复 (GOP Mode Info 的 PixelInformation 是
  16 字节 BITMASK, 之前按 4 字节解析导致 fb_pitch=0); 用户态 displayd
  fb VA 重排 (sys_dma 末尾 0xB2000000 落在内核 ramdisk VA 窗口
  0xB0000000-0xB7FFFFFF 内 -> data abort, 移至 0xB8400000), vgacond
  GOP 后端 + /dev/vga0 图形会话 + keyb0 键入转发 (GPD 实测卡光标
  全链路修复, 真机回归点)。
- 遗留风险 (真机待验): 关 CSM 机器的 0xB8000 文本区可能不接显示
  (vgacon 仅镜像, 不影响串口); BIOS 硬盘/USB 路径 (MBR) 内存探测为
  512MB 假设 (<512MB 内存的老机器不适用, CD 引导路径有 E820)。
- Ventoy 实机使用: 将 `ewokos.iso` 放入 Ventoy U 盘, UEFI 模式可完整启动;
  Legacy 模式仅内核日志。真机 BIOS 兼容性未验证(SeaBIOS/OVMF/QEMU 已实测)。
- 真机排障 (启动日志全程 VGA 可见, 无串口也能定位卡点):
  - UEFI: stub 日志双输出 (串口 + ConOut 固件控制台), 含文件搜索/SFS->
    ISO9660 兜底/内存盘装载各阶段; EBS 后跳内核前在文本屏右上写 "K"。
  - BIOS-CD: stage1 在屏幕底行 (24,40) 起打标记: '1'=stage1 入口,
    '8'=E820 完成, 'R'=INT13h 回退装载中, '.'=每 32KB 块进度; 内核启动
    后清屏转入内核日志 (kout->vgacon 镜像全程可见)。
- 回归: ISO 路径的 ramdisk 保留通过 `kalloc_arch` 在空闲页表挖洞实现,
  `mem_map` 按 CAP_FRAME 权限放行 ramdisk 区间供 sdfsd 映射;
  两条引导路径已固化为 `scripts/iso_test.exp`(UEFI 登录+shell 回环,
  BIOS 内核日志到 sd init 失败/loading init 失败停机), 见"回归测试"矩阵 #9。
  改动 rootfs 后重建顺序: `make basic && make sd-iso`, 然后
  `rm ewokos.iso boot/uefi/esp_iso.img && make iso`。

## system/ 侧驱动总览

| 总线/设备 | 驱动(路径) | 说明 |
|---|---|---|
| USB (UHCI) | `system/libs/bsp/src/bsp_usb.c` + `uhci.c`(x86 HCD) + `system/gui/drivers/usbhostd` + `hid_keybd/hid_moused/hid_touchd` + `usbfat32fsd` | 平台无关 usbhostd 枚举 + x86 UHCI 轮询 HCD; QEMU `-usb -device usb-kbd` 即可验证 |
| USB (xHCI) | `system/libs/bsp/src/xhci.c`(自 raspi5 `arch_bcm2712/xhci.c` 移植) + `bsp_usb.c` 多控制器扁平端口层 | PCI(class 0C/03/30)→ 64 位 BAR0 经 SYS_MEM_MAP_NOCACHE 映射 → 全轮询事件环; 支持 slot 寻址/控制传输/中断 IN(HID 键鼠)/批量(MSC、BT HCI)与 hub(TT/route string)。UHCI 端口索引保持不变, xHCI 端口追加其后, 两类控制器共存于同一扁平端口空间。**真机有 4 个 xHCI**(c6:00.4 / c8:00.0 / c8:00.3 / c8:00.4; 两个 USB4 router 是 prog-if 0x40 不匹配), 键鼠所在的 hub 挂在第三个(c8:00.3)上, 所以 `BSP_USB_NUM_XHC` 必须 ≥4, 否则按总线序扫到前两个就停, 键鼠不可见。QEMU `-device qemu-xhci` ×4 前后对比验证。**真机输入链路**(Linux 侧 `lsusb -t` 实证): c8:00.3 根口 1 → Terminus `1a40:0101`(480M、**Single TT**、4 口) → 其后是 CATEX 84M-LED(12M 全速, 3 个 HID 接口, if0=Keyboard) —— 本板唯一键盘, **必须走 TT**(`tt_slot`=hub 的 slot id, `tt_port`=hub 口)。QEMU 的 `usb-hub` 只有全速型号, TT 分支在仿真里跑不到, 已按 Linux `usb.c` 的 route string(`port << ((level-1)*4)`、根口不计入、上限 15)与 `xhci_configure_hub`(仅 SLOT_FLAG + hub 位 + 口数)逐项核对 |
| SD/MMC | `system/libs/bsp/src/bsp_sdhci.c`(class 0805) → 失败回退 `bsp_rtsx.c`(RTS525A, `10ec:525a`) | 真机读卡器 class 0xff00, 只能走 rtsx 后端; 其 BAR0 为空、寄存器窗口在 **BAR1**(4KB)。rtsx 未在真机执行过(QEMU 无 rtsx 模型), 无卡时 CMD0/ACMD41 均有限超时后退出 |
| 以太网 | `bsp_eth.c` 调度 + `bsp_r8125.c`(RTL8125 2.5G) + `bsp_aqc113.c`(AQC113 10G) | 探测顺序 rtl8139 → r8125 → aqc113; 真机无 8139, 走 r8125(含 rtl_nic 固件加载器与 8125A/8125B PHY 配置)；2026-12-18 已注入 `rtl_nic/rtl8125b-2.fw` 并真机执行 800 actions 成功、DHCP 10.91.8.162 正常。aqc113 是 hw_atl2 代际, ART RX 过滤未实现(可能无 RX), 仅作 r8125 失败时的后备 |
| GPU | `system/libs/bsp/src/bsp_amdgpu.c` / `bsp_amdgpu_gpu.c` / `bsp_g3d.c` | BAR5 寄存器窗口、BAR0 32GB VRAM、BAR2 doorbell；gfx1151 compute 运行时 + portablegl fullscreen compute 3D 通路已接入（`g2dd` 为唯一 GPU owner），完整 G2D/G3D 几何与通用 GLSL 编译器仍缺 |
| 蓝牙 | `bsp_usbbt.c`(在 usbhostd 内, 枚举时 `bsp_usb_bt_probe`) + `bsp_bt.c`(btd 侧客户端) | 真机是 MT7925(USB `0e8d:0717`, bus 3), 固件名按 chip id/fw 版本派生(`mediatek/mt7925/BT_RAM_CODE_MT7925_1_1_hdr.bin`); btd 不自带 USB 栈, 经 `/dev/hid0` 的 `USBHCI_CMD_*` dev_cntl 取 H4 字节流 |
| 日志通道 | `logd`(`/dev/log`) + `klog`(内核控制台) | `slog()` 走 `/dev/log`, **profile 不起 logd 时消息被静默丢弃**; `console_handoff()` 之后内核停写屏幕, 所以用户态 `klog` 只进 COM1(真机无串口)。basic/gui 的 init.rd 已补起 logd 行; xwin 本来就有 |
| SATA (AHCI) | `system/libs/bsp/src/ahci.c`(用户态 HCD) + `drivers/x86/atafsd` | PCI 探测(class 0106)→ABAR 映射→轮询 DMA 读/写/flush; atafsd 在其上挂 ext3; **另提供内核态 AHCI 引导路径**(见 `machines/x86/kernel/bsp/sd.c`)。**本板无 SATA**(真机 lspci 无 0106/0101), init.rd 不起 atafsd, 否则会与 sdfsd 双挂同一 HBA 端口 |
| NVMe | `system/libs/bsp/src/nvme.c` + `drivers/x86/nvmefsd`(自 raspi5 移植, 平台无关) | **全链路实测通过**: PCI 探测→BAR0 映射→控制器使能→IDENTIFY→IO CQ/SQ 创建→ext3 挂载 `/mnt/nvme`→文件数据回读。修复过程修正了 CQE/CDoorbell/CDW 打包、返回值语义等多个 bug, 详见 git 历史 |
| ATA (IDE) | 内核 `bsp/sd.c` + 用户态 `bsp_sd.c` | **全位置探测**(primary/secondary × master/slave, 首个有盘位置作为根盘) + **LBA48**(0x24/0x34); 无 legacy IDE 时回退 AHCI。实测: 根盘置于任一 IDE 位置均可引导 |
| 显示 | `system/libs/bsp/src/bsp_fb.c` + `drivers/x86/fbdisplayd` | UEFI 启动时接管 GOP 配置的 DCN35 4K32b 扫描通路；`fbdisplayd` 初始化 gfx1151 compute 驱动，经 `bsp_fb_dcn_handoff` 重编程/校验 HUBP0 地址/格式/步距，整帧由 GPU compute shader 直接写入扫描缓冲（失败回退 CPU blit）；BIOS 时用 BOCHS DISPI |
| 输入 | USB HID(`hid_keybd`/`hid_moused` 消费 `/dev/hid0`); `ps2keybd`/`ps2moused`/`ttyd` 保留但本板无 PS/2、无串口 | 真机唯一可交互输入是 USB 键鼠, 且必须走 gui/xwin 运行级(basic 的 init.rd 里 usbhostd 行是注释掉的) |
| 电源 | `drivers/x86/powerd` | |
| 内核 VGA console | 内核 `bsp/vgacon.c`(kout 第二输出汇点, uart_write 镜像) | 引导阶段日志/挂死点在 VGA 可见: VA 0xB8000 恒等页在 boot_pml4/内核表/任务表三阶段齐备 (任务表经 clone_kernel_vm -> arch_proc_low_vm); uart_write 有限轮询 (无串口平台不再挂死); loading init 完成后 console_handoff() 内核停写 |
| 用户态 VGA 控制台 | `drivers/x86/vgacond`(/dev/vga0, system 侧接管) | console_handoff 后接管屏幕续写: 直接写 VA 0xBE000000 (内核为所有任务建立的用户可写恒等页, 物理地址 PC 标准 0xB8000), 从内核最后一屏定位续写; 输出侧供 session/login 等使用 (/dev/vga0), 输入侧 (键盘) 待接 |

init.rd(`system/etc/basic/init.rd`)按"探测失败自动退出"的方式后台拉起
atafsd/nvmefsd, 无对应硬件时不影响启动。

## 硬件虚拟化（KVM，Arch x64 等宿主）

镜像与构建宿主无关（macOS/Linux 产物通用）。在开启 VT-x/AMD-V 的 Linux x64
宿主上可用 KVM 加速（TCG 下 NVMe 首命令完成延迟等模拟器时序问题在 KVM 下预期消失）：

```bash
# Arch: sudo pacman -S --needed qemu-full edk2-ovmf
make run ACCEL=kvm          # BIOS + KVM
make run-uefi-kvm           # UEFI + KVM
# 或用现成脚本(含依赖/KVM 可用性检查):
scripts/run-arch-kvm.sh kernel.hdd uefi    # uefi|bios|q35|q35-uefi
```

无 KVM 的宿主默认 `-accel tcg`，行为与此前一致。

**Apple Silicon (M1/M2/M3) Mac 上的说明**：无法用 "Rosetta 2 运行 x86 QEMU +
HVF 加速" 的组合——已实测（最小探针程序 `hv_vm_create`）：Apple Silicon 的
Hypervisor.framework 对 x86_64 VM 直接返回 `HV_UNSUPPORTED (0x4)`，与进程是否
经 Rosetta 转译无关（框架按宿主架构虚拟化）。AS 上 x86 客户机只能 TCG；
Rosetta 跑 x86 QEMU 属双重转译（Rosetta 转译 TCG 生成代码），比原生 arm64
TCG 更慢，不推荐。

## 回归测试

```bash
# 需 expect; 先 make + make run 的产物(kernel.hdd)就绪
expect scripts/boot_test.exp bios|uefi   # 引导->登录->shell->命令回环
expect scripts/periph_test.exp           # USB/SATA/NVMe 外设: 登录后逐项挂载+数据回读
expect scripts/xhci_test.exp             # qemu-xhci 键鼠(xHCI HCD) + UHCI MSC 盘共存
                                         # 含端到端: QMP 按键/mouse_move -> /dev/keyb0|mouse0
expect scripts/iso_test.exp              # ISO 双路径: UEFI 完整启动(内存盘 rootfs) +
                                         # BIOS 内核日志到 sd init 失败(设计内)
expect scripts/iso_matrix.exp bios|uefi  # ISO 硬件矩阵(9 配置): 机型/固件/内存/
                                         # SMP/附加数据盘组合, 结果在 /tmp/iso_matrix/
expect scripts/grub_test.exp             # GRUB 2.14 救援 CD chainload 引导 ISO 的 MBR
                                         # (需 grub-rescue-cdrom.iso, 下载命令见脚本头)
# IDE 位置测试(内核日志会打印 sd: ide pos=N base=..):
qemu ... -drive file=kernel.hdd,if=ide,index=2,media=disk ...   # secondary master
qemu ... -drive file=kernel.hdd,if=ide,index=1,media=disk ...   # primary slave
```

注: OVMF/TCG 下 BDS 枚举偶发先于 ESP FAT 挂载而落入 UEFI Shell, 测试脚本
已内置回退(Shell 中直接启动 `\efi\boot\bootx64.efi`), 对该竞态免疫。
xhci_test 的按键注入用 `scripts/qmp_key.py`(QMP input-send-event 按住
400ms 再释放): HMP `sendkey` 的按下/释放只隔几 ms, 会被 hid_keybd 的
"只保留最新快照"耗尽模型塌缩掉, 真实键盘的按下持续几十至几百 ms 不会。

### 兼容性矩阵实测 (scripts/matrix_run.sh, TCG)

| # | 配置 | 结果 |
|---|------|------|
| 1 | pc + BIOS + IDE primary master | PASS |
| 2 | pc + UEFI + IDE primary master | PASS |
| 3 | pc + BIOS + IDE secondary master | PASS |
| 4 | pc + UEFI + IDE secondary master | PASS |
| 5 | pc + BIOS + IDE primary slave | PASS |
| 6 | q35 + BIOS + AHCI | PASS |
| 7 | q35 + UEFI + AHCI | PASS |
| 8 | pc + BIOS + xHCI 键鼠 + UHCI MSC 盘 (xhci_test.exp, 5 项含键鼠端到端) | PASS |
| 9 | ewokos.iso 双路径 (iso_test.exp): UEFI 完整启动到 shell + BIOS 内核日志到 sd 失败 | PASS |
| 10 | GRUB 2.14 救援 CD chainload 引导 ISO MBR (grub_test.exp), ISO 以硬盘形式挂载 | PASS |
| 11 | ISO 硬件矩阵 (iso_matrix.exp, 9 配置): BIOS pc/q35 × 512/256MB(3);
     UEFI pc/q35 × 1GB/512MB × SMP4 × 附加 IDE/AHCI 数据盘(6), 同一份 ewokos.iso | PASS |

**10/10 PASS**。已知注意事项:
- q35 下 sdfsd/atafsd 等 init 守护进程的 AHCI 重初始化在 TCG 下 ~90s/个,
  登录需数分钟(KVM 即恢复常速); 基础 init.rd 不启动 atafd —— 根盘位于
  AHCI 时它会与 sdfsd 双挂载同一 HBA 端口造成死锁, SATA 数据盘测试请用
  periph_test.exp (pc + 独立 ahci0 设备, 登录后显式 `bgrun atafsd /mnt/sata`)。
- xHCI 键盘端到端在 TCG 下依赖 hid_keybd 耗尽节奏(见其 snapshot klog 注释),
  TCG 下偶发服务不到按键; KVM/真机时序余量大几个数量级, 预期消失。
- 内核 VGA console 覆盖引导阶段(至 loading init 完成、console_handoff);
  用户态启动后的内核日志仍只走串口 —— 守护进程 svc 上下文的 VGA 写会触发
  用户态堆边界问题(已见 /sbin/core data abort), 待查后可移除 handoff。
- GRUB chainload 注意: GRUB 2.14 把它自己的引导盘号传给 DL, `chainloader`
  前必须 `set root=(hd0)`(见 grub_test.exp 头注)。ISO 同时可作为裸硬盘
  引导(`-drive file=ewokos.iso,media=disk -boot c`, 同一份 MBR); 引导扇区
  的 CHS 回退几何经 INT13h AH=08 实测, AH=42 扩展读失败自动回退 CHS。

外设测试前置（一次性）:
```bash
dd if=/dev/zero of=sata_test.img bs=1048576 count=64   # ext3, 含 sata_marker.txt
dd if=/dev/zero of=nvme_test.img bs=1048576 count=64   # ext3, 含 nvme_marker.txt
dd if=/dev/zero of=usb_test.img  bs=1048576 count=64   # FAT32, 含 usb_marker.txt
#  ext3 两个: mke2fs -q -t ext3 -b 4096 -I 128 -F <img> && e2cp <marker> <img>:/
#  FAT32  : mformat -F -i <img> :: && mcopy -i <img> <marker> ::/
```

实测结果 (TCG): **USB 3/3**、**SATA 2/2**、**NVMe 1/1** —— 全部通过
(枚举→挂载→标记文件数据回读; NVMe 挂载时延在 TCG 下波动较大, 测试内置重试)。

## 本轮移植涉及的关键文件

```
machines/x86/kernel/boot/uefi/          UEFI bootloader(main.c/efi_stub.S/
                                        efi.h/bootinfo.h/linker.ld/mkpefi.py)
kernel/platform/x86/arch/x64/boot.S     .uefi 段(64 位 UEFI 入口) + 备用 PD
machines/x86/kernel/bsp/hw_info_arch.c  bootinfo 解析 + AHCI 早期探测/映射
machines/x86/kernel/bsp/sd.c            ATA PIO + 内核 AHCI 回退(引导路径)
machines/x86/kernel/bsp/x86_bootinfo.h  bootinfo 协议
machines/x86/kernel/boot/mkboot.py      双路径磁盘布局(BIOS 段 + ESP + ext3)
machines/x86/system/libs/bsp/src/ahci.c 用户态 AHCI(SATA) HCD
machines/x86/system/libs/bsp/src/nvme.c 用户态 NVMe HCD
machines/x86/system/libs/bsp/src/xhci.c 用户态 xHCI HCD(raspi5 移植; x86 适配:
                                        mfence 屏障、DMA 总线地址=物理、
                                        定宽 32 位 MMIO 访问器 —— GCC 会把
                                        `get32(x)&BIT` 收窄成单字节 MMIO 读,
                                        qemu-xhci(min_access_size=4)下读到错位
                                        字节, HCH 永远观察不到)
machines/x86/system/libs/bsp/src/bsp_usb.c
                                        UHCI+xHCI 双控制器扁平端口模型、
                                        PCI 探测/BAR 映射、MSC 挂载 fork 推迟
                                        到 bsp_usb_poll(修复 /dev/hid0 注册前
                                        spawn 的竞态)
machines/x86/system/drivers/atafsd/     AHCI 上的 ext3 服务
machines/x86/system/drivers/nvmefsd/    NVMe 上的 ext3 服务
kernel/kernel/src/hw_info.c             sys_dma 物理基址页对齐(dma_phy_addr 修正)
system/gui/drivers/usbhostd/usbhostd.c   枚举日志走 klog(slog→klog, 热路径仍静默)
system/gui/drivers/hid_keybd/            耗尽节奏注释(TCG 下按键快照可见性)
```

## AI Max 395 驱动缺口与分阶段实施计划

以下以 `aimax/docs/raw` 的本机采集、当前源码和本轮测试为依据；前面的历史
QEMU 矩阵不代表这些驱动已经通过真机验收。BAR、固件版本、GPU MC 地址和
IP 基址必须重新采集，不能沿用示例机型或旧 BIOS 的数值。

### 基线与状态定义

- 用户已确认真机内核、GOP、USB HID、RTL8125 可用；这些不重新移植，但新制品必须回归。
- 内核容量保持 `MAX_CORE_NUM=64`，实际平台为 32 逻辑核；回归默认 32 核，检查每核调度上线，不退回 8 核。
- 本轮 QEMU 已通过 NVMe 根盘启动、登录、文件读写、48 次成功 FLUSH 及宿主读回。
- 真机 basic/gui/network/xwin 不启动串口，只有 `PROFILE=qemu` 构建和启动 ttyd；无 UART 时保留 GOP/VGA 输出。
- “缺失”指没有对应硬件执行链；“基础”指只有探测/管理；“待验收”指已有实现但没有本轮真机证据。
- 宿主 mock、对象编译、真实链接和 QEMU 测试均为辅助证据，不能替代真机数据与硬件 fence/完成记录。

### 当前缺口清单

| 本机硬件/能力 | 当前状态 | 仍需完成 |
|---|---|---|
| Radeon 8060S `1002:1586` | 基础：BAR5/discovery/VBIOS；GMC/GART、PSP 固件、SDMA ring/fence、MES 调度环/legacy ADD_QUEUE、compute HQD 与离线 gfx1151 机器码真机通过；运行时 BSP `g3d_clear`/`add3`/通用 `bsp_amdgpu_gpu_launch` 与 `copy_rect` 真机通过；portablegl G3D fullscreen compute 通路已接入（gfx1151 预编译后端 + `g2dd` + `bsp_g3d` + `bsp_g2d` GPU blit），ocean 4K `nohud` 约 56-59 FPS、HUD 约 41 FPS；`fbdisplayd` 完成 HUBP0 `dcn_handoff=0`，显示刷新经 `g2dd` GPU blit 到 VRAM 扫描缓冲；`gpuinfo -L` 完成 OTG0 DPMS/timing+viewport 切换验证 | 预编译仅覆盖 ocean fullscreen 内核，缺通用 GLSL 编译器/几何纹理 mesh 内核（ImGui HUD 仍 CPU）、通用 OpenCL，以及 OPTC/DPP/MPC/DIG/PHY 全链路冷启动 modeset |
| NPU5 `1022:17f0 rev11` | 基础：PSP/SMU 固件启动、同步管理邮箱、FW/AIE 版本查询；`npuinfo` 真机加载 429680B NPU 固件（1.1.2.65/AIE 1.1）并取得 AIE metadata（8x6，column-status 504B，core/memory/shim 行列/DMA/锁/事件）；真机 context create（ctx id=15/msix=15/CQ pair 地址）与 destroy rc=0 通过；`MSG_OP_MAP_HOST_BUFFER` 对 64MB 对齐 DMA 缓冲映射 rc=0；`MSG_OP_QUERY_COL_STATUS` 回包 `rc=0 size=504` 并写入 8KB 对齐 DMA 缓冲；BSP 新增 context CQ-pair 独立轮询邮箱（`0x030be000/0x030be004` 与 `0x030bf000/0x030bf004`、SRAM `0x361e000/0x361f000`），真机经该通道发送 `MSG_OP_CONFIG_CU(0x11)`（PDI dev addr `0x4000000 >> 15`、cu_func=0）得到 `rc=0 status=0`；再经 `MSG_OP_CHAIN_EXEC_BUFFER_CF(0x12)` 提交 host heap 中的单槽命令缓冲，真机返回 `status=0x4000003 (INVALID_PARAM) fail_idx=0 fail_status=0x3000002 (APP_INVALID_INSTR)`，证明 ERT 已从命令缓冲取槽并进入指令校验；`MSG_OP_GET_APP_HEALTH(0x114)` 使用 8KB 且按 Linux order-1 8KB 对齐的 DMA 缓冲真机返回 `rc=0 ver=2.0 size=560 ctx=15 dpu_pc=0xffffffff txn=0xffffffff ctx_pc=0x28b06005 fatal=0/0 run=0`；`MSG_OP_GET_TELEMETRY(0x4, HEALTH)` 返回 `rc=0 ver=1.1 size=3072` | 有效 PDI/ctrlcode 内容、合法指令槽与真实计算输出验证；当前占位 PDI/空指令槽被拒绝，不能当成推理完成 |
| PCIe / DMA / 中断 | 基础：枚举/BAR/原子 CF8/CFC、ACPI/MCFG/只读 ECAM、IVRS 解析/导出；内核 NVMe 初始化前 IOMMU 快照、live 及 RAM 限定 DTE 只读诊断已实现；2026-12-18 修复 GRUB multiboot2 引导路径：`x86_multiboot2_setup` 从 RSDP/XSDT 找到并复制 MCFG(0x9A000)/IVRS(0x9E000) 到 bootinfo v5 缓冲并填 `mcfg_addr/ivrs_addr/len`，真机 EwokOS `iommuinfo` 首次得到 early snapshot `version=1 count=1 flags=0`、unit `IVHD=0x40 base=0xfd200000 flags=0x1b error=0 EFR=0x246577efa2254afa`；IOMMU 门禁在确认控制寄存器的 IOMMU/事件/命令/PPR/GT/GA/XT 使能位和运行状态位全为 0 后允许固件遗留的静默 `DeviceTable=0x6703d1ff`/CommandBuffer/EventBuffer 指针，真机 HDA MSI 与 MSI-X host 用例通过 | 固件资源安全接管、AMD IOMMU 开启及按需 PASID/SVA、标准 IOMMU 中断重映射与 DMA 隔离、BIOS/VFCT 交接；当前物理 DMA 仍不隔离（门禁不隐藏此事实） |
| Biwin NVMe `1dee:0090` | 512B LBA 队列、真实 FLUSH、boot_storage 所有权、根盘路径已实现；QEMU 32 核已过；2026-12-18 实现 `bsp_nvme_read_phys/write_phys/read_sg`（PRP 按控制器页分段，`bsp_nvme_caps=3`），并在 `nvmefsd` 初始化执行只读自检：`nvmefsd: phys/sg caps=3 blocks=8 phys_rc=8 match=1 sg_rc=8192 sg_match=1`（与普通读逐页比对一致，未写数据盘）；同时新增 `bsp_nvme_get_temp_mc()` 通过 admin Get Log Page(LID=2) 读 SMART 复合温度，真机 `nvmefsd: smart temp=38.850C`（返回 Linux 后 hwmon nvme 为 `39.850C`，温升一致）；`write_phys` 对 LBA0 写回相同读回内容并复读验证 `write_rc=8 write_match=1`（数据盘日志完整）；2026-12-18 实现多命令批量 IO：`nvme_rw_segments` 将跨段/跨页请求按 `IO_BATCH_MAX=4` 连续填 SQ 后一次门铃，`io_wait_batch` 按 CID 收齐 CQ（兼容乱序完成并在错误状态排空后返回），`bsp_nvme_read_sg`/`read_phys` 均走该流水线；`nvmefsd` 自检扩为 4 个不同 LBA 的 4 页 SG 并发读，真机 `sg_rc=16384 sg_match=1`（与逐页普通读逐字节一致） | GM9000 真机启动、数据盘、持续读写/冷启持久化；4Kn 尚未实现 |
| AQC113 `1d6a:04c0` | 基础：FW reset/shared-buffer、ART、TPS、queue0、DMA 收发已实现；`ethinfo` 真机初始化/MAC 读取对照 Linux eno1 通过（`rc=0`、MAC `70:70:fc:0b:e5:b5`、poll 正常）；新增 MAC 系统环回 `aqc113_set_loopback(0)`，真机 64/256/1024/1500B 帧及连续 80 帧（跨 TX/RX ring 回绕）收发比对全部 `ok=1` | 真机当前 eno1 `carrier=0` 未接网线；链路、ARP/DHCP、双向流量、错误恢复与吞吐仍待接线验收；没有 QEMU 模型 |
| RTS525A `10ec:525a` | 基础：BAR1、HAIMR、供电、SD/DMA 及 sdhcid 回退存在；host 回归通过；`rtsxinfo` 真机无卡探测 `init rc=-1 blocks=0 blk_size=512` 正常退出不挂死 | 低 4GB DMA、插拔恢复与真机卡读写（当前卡槽无卡）；标准 SDHCI 测试不覆盖本机读卡器 |
| MT7925 Wi-Fi `14c3:0717` | 基础（复位/所有权握手）：新增 `mt7925info` 扫描 `c3:00.0`，映射 BAR0(2M)，通过 `MT_HIF_REMAP_L1(0x155024)` 重映射读取 `MT_HW_CHIPID/REV` 并恢复原 remap；真机 `chip=00007925 revreg=00008a00 asic=79250000` 与 Linux `mt7925e: ASIC revision: 79250000` 一致；`-r` 模式按 Linux `mt792x_wfsys_reset`/LPCR 流程执行 WFSYS 软复位、等待 `WFSYS_SW_INIT_DONE(bit4)` 并通过 `MT_CONN_ON_LPCTL` 完成 fw-own/drv-own 握手，真机 `wfsys=00000011->00000011 reset_rc=0 own_rc=0 lpctl=00000000 misc=00000000->00000001`（fw 上电状态位）；已将 Linux 17f0_11 的 `WIFI_MT7925_PATCH_MCU_1_1_hdr.bin`(198112B)/`WIFI_RAM_CODE_MT7925_1_1.bin`(1254904B) 注入测试 rootfs `/usr/lib/firmware/mediatek/mt7925/`；`mt7925info -f` 解析 patch `hwsw=8a108a10 build=20260605184651a n_region=2`（sec0 addr `0x900000` len 39232、sec1 addr `0xe0002800` len 158656）及 RAM `chip=18 eco=00 n_region=5 ver=____000000 build=20260605184805`，与 Linux dmesg 的 `HW/SW Version`/`WM Firmware Version` 完全一致（RAM 5 个 region：addr/len `0x90d000/77200`、`0x2212800/382928`、`0x404000/32720`、`0xe0029400/584656`、`0/176992`） | WFDMA/PCIe 队列、固件 patch/RAM 下载、MCU 命令与事件、扫描/关联/加密、接入 wl0/netd；当前 EwokOS 仍无 Wi-Fi 数据通路 |
| MT7925 BT USB `0e8d:0717` | 基础：真机 `usbhostd` 认领并完成 `BT_RAM_CODE_MT7925_1_1_hdr.bin` WMT 固件下载（`claimed=1 ready=1 stage=READY`）；`btd /dev/bt0` 成功跑通 HCI reset/版本/控制器配置，真机 `btctl scan 8` 发现 5 个设备（4 LE + 1 经典 BR/EDR Panasonic Viera），`state` 回读 `ready=1 scanning=0 devices=5 le_only=4`，usbhostd 4 线程与 HID 键鼠共存正常；控制器不返回 LE Read Local P-256 完成事件，已补主机侧 P-256 软件密钥生成与 ECDH 回退，真机 boot.log 输出 `le_local_p256_software`、扫描仍正常 | 配对/连接/重连真机验收（无可用配对设备），控制器厂商初始化/SC 事件根因，运行时 TX 非阻塞与故障恢复、蓝牙 HID 稳定性验收 |
| HDA `1002:1640`、`1022:15e3` / ALC245 | 基础：两路 HDA 控制器复位/Immediate Command 通信与 codec/子系统/Pin 枚举通过；`audioinfo` 真机完成 speaker/headphone PCM BDL/LPIB 播放；`soundd` 提供 `/dev/sound0`，真机 `soundtest` 与既有 `wavplayer` 完整播出 48k/44.1k WAV（LPIB 持续回绕）；`soundd` 新增 ALC245 内部麦克风捕获（pin 0x12 -> mixer 0x23 input4 -> ADC 0x08，输入流 `0x80/tag1`），`soundtest` 捕获快照得到非零 ADC 样本且 LPIB 推进，`read()` 可从捕获环读取真实样本（`cap-read n=2048`）；`audioinfo` 真机完成 AMD HDMI codec `1002aa01`（converter 0x02 -> pin 0x03）在 `1002:1640` 上的 48kHz/16bit PCM 播放；`soundd /dev/hdmi0 hdmi` 第二实例与 `/dev/sound0` 并存，`soundtest /dev/hdmi0` 通过（修复流复位后未重写 BDL 基址的缺陷）；`soundd` HDMI 路径已接通 DCN 显示侧音频：按 DCN3.5.1 discovery 基址配置 DCCG audio DTO0（phase=240000/module=pclk100Hz=5331200）、Azalia endpoint1（speaker/HDMI connection、LPCM descriptor、AUDIO_ENABLED）、AFMT1/DIG1（AFMT clock/source/channel、60958 channel map、ACR N/CTS、HDMI audio infoframe/VBI/GC），真机读回与 Linux 实测一致（`hdmic=0x1001f`、`afmt_ctl=0x04000801`、`afmt_clk=0x101`、`acr48=0x82280000`、`az25=0x10001`、`az28=0x7f077f01`、`az54=0x80000000`、`dto_mod=0x515900`）；`audioinfo` 真机验证 CORB/RIRB DMA：补 `CORBSIZE/RIRBSIZE=0x02`、`RIRBWP=0x8000`、`RINTCNT=1` 后，ALC `r1=10ec0245/0`、HDMI `r1=1002aa01/0`，`rp=1/wp=1/rirbwp=1`；`soundd` 已切换为 CORB/RIRB verb 路径（PIO 保留回退），双实例日志 `corb=1`；新增 `cs35info` 映射 ACPI `AMDI0010:01` DesignWare I2C（`0xfedc3000`，type=`0x44570140`，tx/rx FIFO 128），并从 DSDT `SPKR._CRS` 定位 CS35L41 复位线 AMD GPIO29（`0xfed81500+29*4`，输出高 `0xf50000`），释放复位后地址 `0x40/0x41` 均读出 `DEVID=0x035a40/REVID=0xb2`（首笔 0x40 读仍 NACK，重试成功）；进一步实现 4B 大端寄存器写并真机验证双路软复位（`SFT_RESET=0x5a000000`）、OTP boot done（`sts4=0x3`）、TEST_KEY 解锁/上锁（`0x55/0xaa/0xcc/0x33`）及 `OTPID=0x08` 读回；新增 `bsp_cs35l41` 完成 B2 errata、OTP unpack、内部 boost（1.0uH/24uF/4500mA）、PLL/ASP/时钟 no-DSP 路由、AMP_EN、global enable（`sts1=0x01400000`/`gen=0`）与 unmute，并接入 `soundd` ALC 实例在流启动后初始化（真机 `soundd: cs35l41 init rc=0`、`cs35l41: initialized 2 amps at 0x40/0x41`，每次 prepare 幂等返回） | 可听输出人工确认、DP 显示侧音频尚未完成；2026-12-18 完成两路 HDA MSI IRQ：`msix.c` 增加无 MSI-X 时的 MSI 能力回退（ALLOC/ARM/MASK/RELEASE，host ASan/UBSan 40566 检查通过），只读 IOMMU 门禁在验证所有使能/运行位为 0 后允许固件遗留的静默 DeviceTable/CommandBuffer/EventBuffer 指针；`soundd` 为 ALC/HDMI 申请 MSI 向量（64/65）、注册 handler 并设置 `INTCTL=0xc0000000`（GIE+CIE）；真机 boot.log 输出 `alc msi irq vector=64`、`hdmi msi irq vector=65`，多次关闭时 `count`/kernel `recv` 一致增长（ALC 34→96，HDMI 5），中断后 `INTSTS/RIRBSTS` 清零，`soundtest`/播放回归通过。CS35L41 HALO DSP 加载/启动/PAUSE-RESUME 与 DSP 路由已真机验证 |
| ACP `1022:15e2 rev70` | 基础：`acpinfo` 映射 ACP BAR0，按 Linux ACP70 初始化/PDM 序列完成 power/soft reset（`0x1024/1028/1000/1004/1014`）、DCCG/ATU 段配置（`0xc00/c04/c08/c0c/c20/c24=83800000/83804000`）、DMIC PTE 表（`0x10000+0x6000` 每页 8B 低/高物理地址+bit31）、WOV/PDM 寄存器（`0x2c04/08/0c/10/20/28/2c/5c/60`），ring 地址使用 ACP 侧窗口 `0x4c00000`；真机 `dmawrite bytes=38400 first=0 nz32=9600`，`lin/lnk` 推进且停止归零；新增用户态 `dmicd` 服务（`/dev/dmic0`，复用 sound PCM capture 协议）与 `dmictest`，真机 `dmicd: ready bar=...a0300000 rev=70 ring=... size=38400`、`dmictest: cap-start rc=0`、`snap1 running=1 lpib=e4a0`、`read n=2048`、`stats running=1 produced=38400 consumed=2048 lin=17ec0`，样本按 `0x80000000` 静音中心转换后为 0；2026-12-18 补充按 Linux `acp70.c` 在 `dmicd` 初始化时写 SMN `0x6c1a4=0x19`（ACP PDM MCLK 分频），真机 `dmicd: ready ... clk=00000050`；同机 Linux `arecord` 等价 ALSA ioctl 捕获 `hw:2,0` 稳态原始样本同样为 `0x80000000`（首帧仅少量旧 DMA 环残留），与本实现一致 | 真实 DMIC 麦克风/声学信号仍待有源声学测试确认（同机 Linux 捕获稳态也为静音）；ACP 与 HDA 仍为独立后端，未做同设备播放/录制混音 |
| 电源、温度、风扇、休眠 | 基础：新增 `tempinfo` 真机通过 SMN 温度寄存器读取 Tctl；新增 `ecinfo` 通过 ACPI EC 端口 0x62/0x66 真机只读取得完整 256B EC RAM 并解码 `0x62/0x70`=CPU Tctl、`0x37/0x38`=辅助温度、`0x76/77` 与 `0x78/79`=两路风扇 RPM（负载下 1019→2218 RPM，Linux ec_sys 对照一致）；新增 `tempd` vdevice `/dev/temp0`，真机 `cat` 读到 `tctl_mc=75875 ec_tctl=75 aux_temp=39 fan1_rpm=1935 fan2_rpm=1898 ec=1`（与 `tempinfo`/`ecinfo` 同轮一致）；`powerd` 改为读取 ACPI EC `ECWR`（EC offset 0x80：bit0 AC 在线、bit1 电池存在）并导出 `/dev/power0` 三字节（valid/AC/battery%），新增 `powerinfo` 真机验证本机 `raw=00 01 00 valid=0 ac=1 batt=0`（本机无电池，AC 在线） | 电池容量/充电字段百分比计算仅有实现、无电池机型未验收；状态栏无电池显示已改为 `AC`/`--` 语义并新增 `/dev/temp0` 温度瓦片（均真机确认进程运行）、多路 SMN/k10temp 传感器、EC 风扇控制/PWM 写语义确认与安全写门控、新增 `pmcinfo` 经 SMN `0x13B102E8/EC` 取 PMC base、映射 `base+0x10000` 并以 SMU mailbox（msg `0x938`/arg `0x9BC`/resp `0x980`）发送 `GET_VERSION(0x02)`，真机输出 `base=fd100000 map=fd110000 value=0a640700 program=10 version=100.7.0`，与 Linux `AMDI000B:00/smu_fw_version=100.7.0`、`smu_program=10` 完全一致；S0ix/LPS0、设备停机/恢复与唤醒链仍待完成；采集日志仅报 S0/S4/S5，不能预设 S3；未确认协议前保留固件风扇控制 |
| USB4 `1022:158d/158e` | 基础（只读探针）：新增 `usb4info` 扫描两路 Host Router（`c8:00.5 158d`、`c8:00.6 158e`），映射各自 BAR0(512K) 并只读 `REG_CAPS=0x39640`、`REG_FW_STS=0x39944`、`REG_DMA_MISC=0x39864`；真机综合回归输出 `caps=00000003 ver=0 hops=3 fw_sts=00000000 icm=0/0 dma_misc=00000000`（两路一致） | NHI ring/中断、连接管理器、USB/PCIe 隧道、热插拔及 DMA 隔离与真实扩展坞/设备验收 |
| CCP/ASP `1022:17e0` | 基础（只读探针）：新增 `ccpinfo` 扫描 `c6:00.2`，映射 BAR2 并读取 PSPv5 `C2PMSG_59(0x109ec)` / TEEv2 `C2PMSG_58(0x109e8)` 版本寄存器；真机输出 `bar2=a0100000 boot=65004000 ver=65.00.40.00 tee=00400065 ver=00.40.00.65`，与 Linux sysfs `bootloader_version=65.00.40.00`/`tee_version=00.40.00.65` 完全一致 | PSP/TEE 命令通道、SEV/TEE 服务、CCP crypto/RNG 数据通路与安全释放 |

证据入口：`system/libs/bsp/src/bsp_amdgpu.c`、`bsp_amdxdna.c`、
`bsp_aqc113.c`、`bsp_rtsx.c`、`bsp_usbbt.c`、`system/drivers/wlan/iwl/pcie.c`、
`system/drivers/powerd/powerd.c`，以及本机 `lspci-nnvvv.txt` 与 `kernel-log.txt`。

### 依赖顺序与验收门槛

依赖主线：`P0 → P1/P2 → P3/P4`；外围 P5 可与 GPU/NPU 大移植并行，
只在实际需要 DMA/IRQ/ACPI 能力时依赖 P2。完整 SVA 不是 discovery 或轮询管理邮箱的前提。

**P0：固件内存与无串口可恢复基线**

1. 先修 UEFI 内存分类：类型 3/4 为 BootServices，5/6 为 RuntimeServices；
   Runtime、ACPI、MMIO、PAL、persistent、unaccepted 不注册为普通可分配 RAM。
2. 固定 32 核回归，保持 GOP、HID、RTL8125；独立保存 RAM/kernel 日志及用户态 `/dev/log`，
   不以串口作为真机成功或故障恢复的必要条件。
3. 导出位置按 boot_storage 分流：NVMe 根可写持久根，RAM 根只写已确认挂载的测试卷；
   没有可写持久介质时保留 RAM/拍屏，不盲写 Linux 分区。
4. 门槛：EFI 分类单测、32 核 BIOS/UEFI 回归、最新制品内的 ELF/驱动内容核对；
   真机 3 次冷启、30 分钟负载无 panic，并能留下失败记录。

**P1：复用已有网盘实现，完成真机闭环**

- AQC113 显式选卡，独立接口测试，保留 RTL8125 救援链和原默认路由。
  先链路/ARP，再双向流量、回绕/背压、恢复与吞吐；“初始化成功”不是收发验收。
- NVMe 先只读、唯一 owner 与根盘启动；写测试仅使用获授权的独立卷，
  验证小写/reopen/已有读 FD 可见性、FLUSH 完成、冷启后 Linux 只读比对。
- 不重做已修的 BAR 高位、MMIO 窗口、boot_storage 与文件大小可见性链。

**P2：补齐平台能力，分层启用而不是全局开关绕过**

- 采齐本机 MCFG/IVRS/VFCT 与资源表，校验 ACPI 长度/校验和/地址；实现 ECAM 与扩展配置。
- 建立每设备 DMA 映射/失效/故障记录，再分层启用 AMD IOMMU；先受控映射，再按 context 需要补 PASID/SVA。
- 补 MSI-X 分配、表映射、mask/enable、释放及恢复顺序；现有轮询可用路径继续保持。
- 门槛：CF8 与 ECAM 低配置一致、扩展 cap 可读、DMA 读回/隔离、IRQ 无串扰。
  不能靠全局关闭 IOMMU 把错误隐藏起来。

**P3：GPU 从最小硬件闭环逐级推进**

1. 真机 discovery 确定 SDMA/MP0/MP1/NBIO 的真实版本及基址，采齐匹配固件和保留区。
   CPU BAR 地址、GPU MC 地址与 IOVA 分开记录；不覆盖 GOP/PSP/固件区域。
2. GMC/GART 与单队列 SDMA：硬件写 fence、copy/fill、全缓冲字节比对与超时后安全停机。
3. 离线编译已知 gfx1151 算例，明确机器码/参数 ABI，补 CP/MEC/MQD/HQD 和 compute 提交。
4. 门槛：ring 指针推进、硬件 fence、多个尺寸的输出对照；之后才接 OpenCL/G3D 和完整显示模式设置。
   CPU fallback 不作为 GPU 执行证据。

**P4：NPU 从固件管理到真实执行**

1. 核对官方 WHENCE 固定的 `17f0_11/1.7_npu.sbin.1.1.2.65`、许可与 hash。
   2026-12-17 已从本机 Linux 安装的 `npu.sbin.1.1.2.65.zst` 只读取得未压缩实体 429680B，
   SHA256 `3e3c996ef1e562e96ee4c4d90faa9faf1132c72da3af1bcf35d592cc34903fed`；
   Linux sysfs 缓存版本也为 1.1.2.65，但许可/官方原像一致性及 EwokOS 固件启动仍待核对，不自动部署。
2. 复用 PSP/SMU/mailbox，采 AIE metadata，补 context、PDI/ctrlcode 装载及所需 PASID/DMA 映射。
3. 用已知正确的向量/矩阵负载验证真实完成、输出、错误传播与安全释放，再做推理框架兼容。
   FW/AIE 版本查询成功不能替代执行验收。

**P5：外围批次与整机电源**

- 第一批：RTSX 错误路径/只读卡验证、BT 异步接通、SMN 温度；不等待整个 GPU 后端完成。
- 第二批：MT7925 Wi-Fi 与模拟 HDA；分别验证扫描/关联/传输及真实音频 DMA/耳机输出。
- 第三批：双 CS35L41 扬声器、ACP70/DMIC、USB4 隧道；保留独立验收与资源隔离。
- 最后：EC/风扇与 AMD PMC/LPS0、整机 suspend/resume、唤醒和外设恢复。
  未知风扇/电源寄存器不试写，标准 xHCI 和降低轮询都不算 USB4/整机休眠支持。

### 当前实施进度与操作边界

- 2026-12-17 SSH 重新接通本机 aimax，当前运行 Linux 7.0.0-48，不是 EwokOS。
  Wi-Fi `10.91.9.237` 出现空 banner 后改用已确认的有线 `10.91.9.246`，保留主机密钥校验。
  只读采得 GPU discovery：GC 11.5.1、SDMA0 6.1.1、MMHUB 3.3.1；NPU 为 1022:17f0 rev11，
  Linux 缓存 FW=1.1.2.65，获取 429680B 实体。PCI BAR 为本次 Linux 分配值，不作为 UEFI/EwokOS 固定地址。
  `sudo -n` 需交互认证，随后由用户本人导出 IVRS/MCFG/VFCT；已拉取真实表 502/60/17540B，
  各表完整长度/校验和及板端 SHA256 对照通过，未绕过权限。Linux 日志的 IR/Translated 状态不证明固件交接状态。
  EwokOS 分区 `/dev/nvme0n1p2` 当前在 Linux 挂载于 `/mnt/ewokos`，未写分区/安装制品/复位/重启。
  Linux 已绑定设备不运行 EwokOS 裸 MMIO/复位驱动；真实 EwokOS 验收须确认授权、启动方式和恢复入口。
  真机原始表 SHA256：IVRS `2c6b630814bf8b4e2adce15c56a21208cc4c60726c0baad7022cb3d7ca29ade4`，
  VFCT `f18cae13f2d4a6e37dbbe4ad2010f3545d6bfd0e70d9eb1064dc30ec91dfb28a`，
  MCFG `8b78e1f2270e77c06f5421167e736c2f7fa1955a6e22c13c80ac1fe07ff817cb`。
  MCFG 为 segment0/bus0–255/base0xe0000000；IVRS 有5块、27设备、6条HID，IOMMU base0xfd200000。
  AMDI0020 ID00–ID04 原始 requester0xa5，Linux `add_acpi_hid_device` 日志打印 `devid & ~7` 得到 root_devid0xa0，
  本次启动无 IVRS override 参数；MSFT0201 requester0x60、整数 UID 原始字节0100。保留原始身份，不照日志改表。
  VFCT 精确匹配 c6:00.0/1002:1586，首镜像偏移76、长度17408，ATOM header偏移400/44B/rev2.3，
  BIOS版本113-STRXLGEN-001；偏移17512有合法28B空尾记录，已修 acpiinfo 跳过零载荷、不计作VBIOS或坏ATOM，
  非空坏镜像仍失败。合成错误路径 O0/O2 各90项通过，真实表完整生产解析/CLI 的两档ASan/UBSan通过。
  同一份源码还在该 Linux 真机 GCC15.2 原生 O0/O2 运行并通过，输入无修改、无MMIO/固件执行/设备接管；
  这是真实固件数据的软件验证，不是 EwokOS 驱动或硬件执行验收。真实数据回归入口为 `kernel/scripts/test_acpi_real_host.py --directory DIR`。
- P4 新增 AIE metadata 管理查询：opcode0xE/48B响应，解析列状态大小、版本、阵列行列与core/memory/shim的
  行区间、DMA channel、锁和事件数，完整长度/status/边界/重叠失败不部分更新输出；列状态大小不当作MMIO地址步长。
  npuinfo 查询失败仍走停机，PSP停止失败保留DMA缓冲；O0/O2 宿主字段/故障/重复查询与释放保持测试通过，
  全BSP重编和真实npuinfo ELF链接通过。2026-12-18 真机 EwokOS 验证：从 Linux 固件实体解压
  `npu.sbin.1.1.2.65`（429680B，SHA256 `3e3c996e...3fed`）注入 rootfs `/usr/lib/firmware/npu.sbin` 后，
  `npuinfo` 经 PSP 启动固件并读回 `firmware 1.1.2.65 / AIE 1.1`；metadata opcode 0xE 真实响应解析出
  `AIE array 8 columns x 6 rows, column-status=504 bytes, version=1.1`，core rows=4 start=2
  DMA-channels=2 locks=16 events=4、memory rows=1 start=1 DMA-channels=6 locks=64 events=6、
  shim rows=1 start=0 DMA-channels=2 locks=16 events=4；npuinfo 在查询后正常停机释放且 ps 正常。
  随后真机验证管理命令 `MSG_OP_CREATE_CONTEXT(0x2)`/`MSG_OP_DESTROY_CONTEXT(0x3)`：
  请求 aie_type=1/start_col=0/num_col=1/1 CQ pair/pasid=0/priority=HIGH，固件返回
  `ctx id=15 msix=15 cq_pairs=1`，CQ pair 队列寄存器/SRAM 地址
  `x2i head/tail=030be004/030be000 buf=0361e000 size=0x400`、
  `i2x head/tail=030bf004/030bf000 buf=0361f000 size=0x400`，destroy 返回 `status=0`。
  进一步验证 `MSG_OP_MAP_HOST_BUFFER(0x106)`：64KB 对齐的 64MB DMA 缓冲映射返回
  `status=0x4000003 (INVALID_PARAM)`，改为 64MB 对齐（物理 0x24000000）后返回
  `status=0`、映射成功，随后 destroy 仍为 0；说明 firmware 校验 host buffer 地址对齐。
  同轮 `MSG_OP_QUERY_COL_STATUS(0xD)` 在 active ctx(col0) 下以 8KB 对齐 DMA 缓冲请求返回
  `status=0 size=504`；综合回归再次确认返回 `size=504` 且缓冲内容被更新为 `w0=0x83cb3000`，
  随后 destroy rc=0。2026-12-18 进一步补齐 NPU context user-channel：按 Linux NPU5 `create_ctx_resp`
  的 CQ pair 地址（x2i head/tail=030be004/030be000、buf=0361e000 size0x400；i2x
  head/tail=030bf004/030bf000、buf=0361f000 size0x400）初始化第二个轮询邮箱，验证
  `MSG_OP_CONFIG_CU(0x11)` 请求路径（64MB 对齐 host buffer 作为 dev memory base 0x4000000，
  PDI_ADDR=(0x4000000>>15)，cu_func=0）真机返回 `config_cu rc=0 status=00000000`，
  context destroy 仍 rc=0。随后通过同一 context 通道发送 `MSG_OP_CHAIN_EXEC_BUFFER_CF(0x12)`：
  在 64MB 映射 heap 偏移 0x1000 放置单槽 `cmd_chain_slot_execbuf_cf{cu_idx=0,arg_cnt=1,arg0=0}`
  （dev addr 0x4001000，size=12，count=1），firmware 返回 `rc=-1 status=04000003
  fail_idx=0 fail_status=03000002`，对应 `AIE2_STATUS_INVALID_PARAM` 与
  `AIE2_STATUS_APP_INVALID_INSTR`；说明 context 通道、命令缓冲获取和 ERT 指令校验链路已打通，
  仍缺有效 PDI/ctrlcode 与真实计算输出。随后补 `MSG_OP_GET_APP_HEALTH(0x114)` 查询：
  Linux `amdxdna_alloc_msg_buffer` 要求消息/报告缓冲至少 8KB，先用 1KB 时失败；改为 8KB 并
  按 Linux order-1 对齐（8KB 对齐）后真机返回 `app health rc=0 ver=2.0 size=560 ctx=15
  dpu_pc=ffffffff txn=4294967295 ctx_pc=28b06005 fatal=0/0 run=0`，证明 context 健康报告
  写回 host DMA 缓冲成功。再补 `MSG_OP_GET_TELEMETRY(0x4)` type=HEALTH(1) 查询，同 8KB
  对齐缓冲真机返回 `telemetry rc=0 ver=1.1 size=3072 w0=ffffffff w1=ffffffff`，报告写回
  host 缓冲成功。

- P3 GPU 基础在 aimax 真机 EwokOS 10.91.8.162 已验证：MMHUB 3.3.1 GART 初始化（FB/GART 区间、
  1MB GART 表与 dummy 页）后，MP0 14.0.1 PSP ring 创建成功，完成 LOAD_TOC（tmr_size 0x08c00000）、
  SETUP_TMR、17 个 IP 固件（SDMA 6.1.1、GC 11.5.1 PFP/ME/MEC/MES/IMU/RLC）及 AUTOLOAD_RLC；
  冷启时 GMU/IMU 处于 GFXOFF，驱动通过 MP1 邮箱发送 DisallowGfxOff(0x1A,0) 与 EnableGfxImu(0x16,1)
  唤醒（reset_ctrl 0x10→0x1f、RLC_RLCS_BOOTLOAD_STATUS bit31 置位），热态跳过重复 SMU 唤醒；
  GFXHUB 11.5.0 按 Linux 对应配置系统光圈与 VMID 1..15、TLB 失效应答正常。GC 基址 0 上单队列 SDMA
  完成 4KB/64KB/256KB 的 COPY_LINEAR 与 CONST_FILL（fillsize=2 为 32 位填充，0 实测只重复低字节），
  硬件 fence 写回、全缓冲逐字节比对及 rptr=wptr 均通过；POLL_REGMEM 持续等待时超时后清 RB/IB_ENABLE
  并置 F32 HALT，停车状态确认成功，再次初始化可恢复并重复全套通过。
- P3 compute 路径在 aimax 真机验证：LLVM/clang 23 离线编译 gfx1151 算例 fill_u32（wave32、2 user SGPR、
  s[0:1] kernarg 指针、s2 workgroup_id_x、v0 workitem_id_x，kernarg={u64 out_mc,u32 n,u32 seed}，
  descriptor rsrc1=0xe0af0000/rsrc2=0x00000084/rsrc3=0x00000010），双 MES pipe GP3 版本
  01025086/0602d06f 激活；KIQ 通过 SET_RESOURCES/MAP_QUEUES 装载 VRAM 内 MQD 并完成 PM4 scratch
  fence，compute HQD 反入队重挂后用 CP_HQD_PQ_WPTR_LO 直接推进，WRITE_DATA 内存 fence 验证通过；
  SET_SH_REG 装载 compute 状态后以 DISPATCH_DIRECT（shader type=compute、initiator=0x0000a045、
  64 线程/组）提交，RELEASE_MEM 使用 CS_DONE/index6，dispatch 前后 ACQUIRE_MEM GCR_CNTL=0x0000c3b1
  做 L1/L2 失效与写回。真机 4096/65536/262144 字节三档输出逐字匹配，fence 55aa0000/1/2、rptr/wptr
  推进（0x48/72、0x8b/139、0xce/206）均通过，冷启动单次 -C 可自动完成整套 bring-up 与 compute。
- P3 MES 计算队列真机收敛（2026-12-17/18）：MES 调度固件版本 0x86 >= 0x47，必须走 MES legacy queue map：
  KIQ 只负责用 PM4 MAP_QUEUES 把 MES 调度环挂到 me=2/eng_sel=5（MQD 为 me=3/pipe=0，doorbell 0x16），
  之后所有 API 走 MES 调度环（me=3/pipe=0）：SET_HW_RSRC（VMID mask 0xff00、compute_hqd_mask=0xc、
  gfx_hqd_mask=2、sdma=0xfc、aggregated doorbells 0x800..、g_sch_ctx/query_fence/api_status 均放 GART WB 页）、
  SET_HW_RSRC_1（enable_mes_info_ctx=1，cleaner_shader_fence_mc_addr 指向 MES_RES1 页）、QUERY_SCHEDULER_STATUS、
  MISC CHANGE_CONFIG(opcode14/subop8)、ADD_QUEUE（queue_type=1、map_legacy_kq=1<<13、doorbell=6）；每次 API 后
  紧跟一条 QUERY_SCHEDULER_STATUS 状态帧并递增 fence，需同时等待 API fence 和 query fence。关键结论：
  compute MQD 经 GART/GPU VA 映射（如 7fff00103000）时 ADD_QUEUE 成功，直接放 VRAM MC 时在本冷启环境会挂死；
  KIQ SET_RESOURCES 的 scratch fence 有时返回 0，但 MES legacy ADD_QUEUE 与后续 dispatch 仍正常（已保留重试并记录）。
  另外补齐 GC/RLC 前置：RLC_CSIB 0x3c0B clear-state 缓冲（地址/长度）、RLC_SRM_CNTL|=3、RLC_CNTL bit0；
  GB_ADDR_CONFIG=0x343、CP_MAX_CONTEXT=7、CP_DEVICE_ID=1、各 VMID SH_MEM_CONFIG=0xc00c（VMID1..15 SH_MEM_BASES=0x10002）、
  VMID1..15 GDS 清零；MEC_ME1_HALT 在 MES API 完成后清除。真机 compute WRITE_DATA fence=1234abcd、
  4K/64K/256K shader dispatch 全部 match=1（fence 55aa0000/1/2）、GART 零拷贝 SHM add3 match=1/fence=55aa9999。
  运行时 `bsp_amdgpu_gpu.c` 已同步该 MES/GART 路径并在冷启运行时-first 测试中通过 `g3dtest` 两次 `bsp_g3d_clear`
  （init rc=0、clear1/2 ok=1）；注意同一启动窗口只应有一个 GPU 初始化者：runtime-first 后再跑 gpuinfo -C 会因
  MES/KIQ 已被占用而 KIQ scratch 超时，测试脚本按本轮模式选择顺序。
- P3 OpenCL/G3D 与显示前置真机推进：离线编译 gfx1151 多缓冲算例 add3（kernarg={u64 a,b,c;u32 n}，
  rsrc3=0x20），在 EwokOS SHM_NOCACHE 连续物理段上写入 MMHUB GART PTE（补 SYSTEM 位并刷 GFXHUB
  VMID0 TLB），以 GART 虚拟地址 7fff00100000/101000/102000 作为 kernel 参数，GPU 直接读两路
  shm 并写回第三路，1024 字逐项比对 match=1、fence=55aa9999，证明 OpenCL/G3D 零拷贝缓冲模型可走通。
  另加只读 DCN 3.5.1 探针（discovery hw_id 271，BASE_IDX 2）：真机读出 DCN_VM_FB_LOCATION
  base=0x8000/top=0x8bff/offset=0x480，OTG0 活动模式 3840x2160、total 4000x2222、sync 32x5、
  frame counter 递增，OTG1..3 关闭；OTG/链路时序寄存器仍未改写，`-L` 现已加入只读 HPD 状态与
  DCN `DC_I2C` EDID 读取探测。仍缺 OpenCL/G3D 编译器与 g2dd/bsp_cl/bsp_g3d 接入，以及 DCN 链路/时钟
  探测后的完整 modeset。
- P3 DMCUB 固件真机初始化通过（2026-12-18）：`gpuinfo -M` 先经 PSP `GFX_CMD_ID_LOAD_IP_FW type=51`
  装载 `dcn_3_5_1_dmcub.bin`，再按 Linux DCN35 流程复位、布置 CW3(VBIOS)/CW4(mailbox 16KB)/
  CW5(trace)/CW6(fw_state)/REGION5/REGION6 窗口，写入 boot options `0x0a800280`、从 MP0
  `C2PMSG_58` 读 psp_version（本例 `0x00400065`，`SCRATCH15` 按 Linux DCN35.1 无 DMCU 的方式写 0）、
  打开 DMU 时钟门并释放 DMCUB 复位。关键结论：`DMCUB_REGION3_CW*_OFFSET` 与
  `REGION5/6_OFFSET` 必须写原始 VRAM 物理/MC 地址（本实现 `0x801e...`，Linux 实测 `0x8bff...`），
  不能按 `DCN_VM_FB_LOCATION_BASE/OFFSET` 做 `-fb_base+fb_offset` 换算；否则固件写完版本后停在
  `SCRATCH0=0x80`。修正后真机 `gpuinfo -M` 输出 `booted=1`、`SCRATCH0=0x83`
  （dal_fw+mailbox_rdy）、`SCRATCH1=0x09003f00`、`DMCUB_CNTL=0x001900c6`、fault 寄存器为 0、
  trace buffer 出现固件条目；GPINT `GET_FW_VERSION` 也回读 `0x09003f00`。
  同轮还验证 inbox1 邮箱通路：发送 `QUERY_FEATURE_CAPS`（type=6、ret_status=1、payload=14）收到
  `hdr=0x0e000006`、`ret_status=0` 回包；10 组 `QUERY_HPD_STATE`（legacy DDC 0..4 与 DPIA 0..4）
  均收到回包，legacy DDC 返回 `status=7`（protocol error），DPIA 返回 `status=0/result=0`。
  Linux 侧当前唯一连接显示为 `HDMI-A-1`（3840x2160），DP-1..7/eDP-1 均 disconnected。
  P3 显示链路真机推进（2026-12-18）：`gpuinfo -L` 读出 DCN HPD0..4，HPD1 `status=0x12/sense=1`、
  其余 sense=0，与 Linux HDMI-A-1 对应；随后用 DCN `DC_I2C` 硬件引擎 engine_id=1（DDC2 SPEED/SETUP
  寄存器 0x1ea4/0x1ea5，CONTROL DDC_SELECT=1，prescale=120/threshold=2/start-stop timing=2，
  SETUP=0x03000048）分块执行“写偏移 0 + 读 16 字节”两段事务，完成仲裁/status done/环形缓冲读取，
  真机读出完整 256 字节 EDID：首块校验和 0、`mfg=SOA product=0x3221 ver=1.3 size=70x39cm`，
  首选 DTD `3840x2160@59.981Hz pclk=533.12MHz htot=4000 vtot=2222 por=48/3 sync=32/5`；
  第二块（偏移 128）校验和 0、CTA rev3，VIC 列表
  `16,1,2,3,4,16,19,31,32,33,34,60,61,62,93,94,95,96,97`，HDMI VSDB 物理地址 `1.0.0.0`，
  另解析出 `1920x1080@60.000` 与 `3840x2160@60.005` 两个 CTA DTD；与 Linux
  `/sys/class/drm/card1-HDMI-A-1/edid` 实测完全一致。未改 DDC GPIO mask 仍成功
  （Linux 侧 DDC2 mask=0xcf401010/y=0x101，本机 mask=0xcf400000/y=0x101）。
  同时确认当前 HDMI 输出通路为 DIG1/HPD1：`DIG1_DIG_BE_CNTL=0x10000200`
  （`DIG_HPD_SELECT=1`、`DIG_FE_SOURCE_SELECT=2`），`DIG1_HDMI_CONTROL=0x00010017`，
  其余 DIG0/2/3 未启用；这证明裸机侧已打通 HDMI HPD/DDC I2C、完整 EDID/CTA 读取与
  DIG1 通路识别。随后按 EDID 首选 DTD 计算 OTG0 时序寄存器（H_TOTAL=3999、H_BLANK
  start=3952/end=112、V_TOTAL=2221、V_BLANK start=2219/end=59、sync=32/5、极性 H/V=0/1），
  与真机当前 OTG0/Linux live 读数逐项一致（`match=1`）；写回全部 8 个 OTG0 timing 寄存器后
  读回 `ok=1`，frame counter 在写入期间继续从 3728 推进到 3730，首次在真机完成由 EDID 驱动的
  DCN OTG 时序寄存器编程验证。进一步利用 EDID CTA 1080p DTD 做动态切换与恢复：写 1080p
  （ht=0x897/2199、vt=0x464/1124）读回 `ok=1`，frame counter 由 1018 推进到 1026；随后按
  原始 4K 保存值恢复（ht=0xf9f、vt=0x8ad）`restore cur ok=1`，frame counter 继续 1026→1028，
  证明 OTG0 时序可在 4K 与 1080p 间动态重编程并恢复；当前仅改 OTG timing 寄存器，整条
  OPTC/HUBP/DPP/MPC 与 DIG/HDMI/PHY 链路 modeset 仍需后续接入。2026-12-18 在 `gpuinfo -L`
  补 OTG0 DPMS 关/开验证：按 Linux DCN35 `optc35_disable_crtc/enable_crtc` 顺序写
  `OPTC_DATA_SOURCE_SELECT`、`OPTC_MEMORY_CONFIG`、`OTG_CONTROL.OTG_MASTER_EN`、
  `VTG0_CONTROL.VTG0_ENABLE`，等待 `OTG_CLOCK_CONTROL.OTG_BUSY` 与
  `OTG_CURRENT_MASTER_EN_STATE` 归零；真机日志
  `dpms stop=1 frame_stop=0->0/1 resume=1 frame_run=1->3/1 ctl=00010201 vtg=88ab0000 src=fff00000`，
  关停期间 frame counter 归零不推进，恢复后连续推进，随后恢复原寄存器值。再把 `EDID CTA 1080p`
  时序写入移到 OTG0 DPMS 关停窗口内：关停后写入 1080p timing（读回 `alt_timing=1`），重新使能后
  frame counter 连续推进（`frame=1->9/1`）；再次关停并写回原始 4K timing（`restore_timing=1`），
  重新使能后继续推进（`frame=0->3/1`）；同时在 blanked 窗口内把活动 HUBP0 plane viewport
  `PRI_VIEWPORT_DIMENSION` 从 3840x2160（0x08700f00）改为 1080p 的 1920x1080（0x04380780）
  并读回（`alt_timing=1`），恢复时写回原值并读回（`restore_timing=1`），日志
  `DCN OTG0 modeset alt_timing=1 frame=1->9/1 vp=04380780->08700f00
  restore_timing=1 frame=0->3/1 vp=08700f00`（第二个 vp 为恢复后的原值）。这验证了
  OTG/HUBP viewport 与 DPMS 的 modeset 握手；DPP/MPC 与 DIG/HDMI/PHY 全链路仍未接入。
  另修正 `bsp_g3d_clear` 将任意填充分提交失败一律归为瞬时 `G2D_ERR_FAILED`，避免一次冷启失败
  把 GPU 能力永久锁成 NOT_SUPPORTED；构建机已重编 libbsp.a、gpuinfo、g2dd、`root_x86.img` 与
  `/tmp/g3dtest`（含上述修复），综合回归真机 `g3dtest clear1/clear2 ok=1`。随后把离线 gfx1151
  多缓冲 `add3` 核移植到运行时 BSP：新增第二个 compute shader VRAM 槽和
  `bsp_amdgpu_gpu_add3_phys(a,b,c,bytes)`（三个 physical buffer 经 GART 映射、kernarg 指向
  三路 GVA、与 fill 共用 MES/compute 提交与 fence 路径）；真机 runtime-first 回归输出
  `g3dtest: add3 rc=0 ok=1 p0=00000008 end=00002000`，与 `clear1/clear2 ok=1` 同轮通过。
- P3 显示通路切换到 GPU（2026-12-18 真机验证）：`fbdisplayd` 在 `bsp_fb_init` 后初始化 gfx1151 compute
  运行时，`bsp_fb_dcn_handoff` 通过 HUBP0 `SURFACE_UPDATE_LOCK` 编程/校验 3840x2160 ARGB8888 线性扫描
  （`surcfg=00000008 pitch=eff addr=0/80`，OTG0 frame counter 持续推进），并在每次 flush 用新的
  gfx1151 `copy_rect` compute shader 经 GART 将显示 shm 整帧写入 VRAM 扫描缓冲（`dst=8000000000`）。
  关键修正：VRAM 目的页的 GART PTE 基址须按 MMHUB `mc - fb_base + vram_off` 转换（`0x480000000+offset`）
  而非直接使用 BAR0 地址；源 shm 是可缓存内存也无需 NOCACHE（PTE 带 snooped 位，真机 cacheable 源
  逐字比对通过）。真机日志 `fbdisplayd: gpu display path ready dcn_handoff=0`，`fbdisplayd` CPU 占用
  从旧 CPU blit 的约 30% 降到 0%，`fbcheck` 读回扫描缓冲与显示 shm 全帧一致 `mismatches=0/8294400`；
  离线实测 3840x2160 GPU copy 约 2ms。另修正 compute ring 回绕填充 PM4 NOP 包头：总长 pad 的
  NOP 计数应为 `pad-2`（单 DW 用 gfx11 `0xFFFF1000`），原 `pad-1` 会让 CP 多吃一 DW 导致约
  第 61 次拷贝后 fence 超时回退 CPU；修正后 100 帧连续 GPU 整帧刷新约 197ms（约 2ms/帧），
  200 帧（跨多次 ring 回绕）无失败、`fbdisplayd` 保持 0% CPU。初始化或 GPU blit 失败时保持 CPU
  blit 回退；显示链路时序/DIG/PHY 仍沿用 GOP 预置状态，完整冷启动 modeset 仍待接入。测试探针
  （gcopyprobe/gpufull2/fbcheck/drawtest）只入临时 rootfs，不进默认镜像。
- P3 portablegl 3D（ocean）接通与性能（2026-12-18 真机验证）：
  - 架构：GPU owner 从 `fbdisplayd` 迁移到 `g2dd`（`init.rd` 在 `fbdisplayd` 前启动
    `/drivers/strix.halo/g2dd /dev/g2d`）；`fbdisplayd` 只保留 `bsp_fb_dcn_handoff`，显示刷新经
    displayd `g2d_blit_to_phy` → `g2dd` → `bsp_g2d_blt_phy` 走 GPU `copy_rect`，源/目的 shm 均可保持
    cacheable（PTE snooped 已验）。`bsp_g2d_blt`（1:1）与 `bsp_g2d_blt_phy` 均走 GPU copy，EGL present
    的 `graph_blt`/xserver 合成不再由 g2dd CPU 软件拷贝（原先 4K present 约 300ms/帧，现约 2-8ms）。
  - gfx1151 预编译后端：新增 `system/libs/gfx1151compiler`（`gfx1151_pglc.c` + `ocean_gfx1151.h`），
    `system/make.inc` 导出 `PGL_G3D=yes`、`PGL_G3D_FRONTEND=no`、`PGL_G3D_COMPILER_DIR=.../gfx1151compiler`；
    后端实现 `<pglcompiler.h>` 全契约，按 ocean fragment 源 FNV64 命中离线编译的 gfx1151 compute 内核
    （`ocean_cs`：2037 words，rsrc1/2/3=`e0af0005/184/3f0`，local 64x1x1，karg
    `{u64 out;u32 stride;f32 time;f32 resx;f32 resy}`，uniform 反射 `iGlobalTime@0/iResolution@1/pglc_cs_stride@4`），
    序列化为标准 `g2d_pgl_program_blob_t` + 36B gfx1151 trailer（rsrc/local/karg）。
  - BSP：`bsp_g3d_program/draw` 解析 wire blob，fullscreen 程序按 `gx=ceil(w/64), gy=h` 派发；新增通用
    `bsp_amdgpu_gpu_launch`/`bsp_amdgpu_gpu_map_phys`（动态 shader VRAM 窗口 `0x700000` 起、按 code
    指针缓存 16 槽），并对 GPU init 与提交加锁（g2dd 多 worker 并发、viewer/display blit 与 draw 并发会
    踩共享 compute ring/karg/fence，加锁后稳定）。
  - 编译：同步 `projects` 子集（`projects/make.inc`、`projects/opengl/libs/gles`、`projects/imgui`、
    `projects/3dapps/opengl/ocean`）到构建机，`ocean/Makefile` 的 `GPU_HWS` 加 `strix.halo`；用
    `PGL_G3D=yes PGL_G3D_FRONTEND=no` 构建 `libGLESv2.a`/`libEGL.a`/`libimgui_gles.a`/`ocean`。
  - 性能（真机 3840x2160）：GPU 4K ocean 内核约 4-5ms/帧（独立 probe 4K 5ms、逐像素 8294400 非零）；
    `ocean nohud fpsfile:/tmp/ocean.fps` 约 56-59 FPS（EGL swap 约 1.8-9ms，`PGL_PRESENT_DIRECT`/flag
    `/home/root/pgl_direct` 直接 present 时约 1.8ms）；带 ImGui HUD 约 41 FPS（ocean 进程 CPU 约 62%：
    ImGui texcol mesh 内核尚未预编译，HUD 走 CPU raster，场景仍 GPU）。GPU draw 与 present blit 均通过
    fence；ocean 稳定运行（含连续 killall/重启动）后 `g2dd` 进程 CPU 约 3-4%，空闲约 0-1%。
  - g2dd CPU 占用优化与 CPU 回退分析（2026-12-18）：
    * 首要根因是 GART 映射缓存耗尽：原 `_gart_cache[32]` 不淘汰、`_gart_next_page` 只增不减，g2dd
      处理 4K 多缓冲（draw 输出 + EGL present + compositor + display shm）时，遇到超过 32 个不同物理段后
      每帧重新写整页表并刷 TLB；512MB GART VA（`GCVM_GART_SIZE/8` 页表项）被约 15 个 4K 缓冲耗尽后
      `gart_map_phys` 返回 0，`bsp_g2d_blt` 回退 `arch_g2d_blt` CPU 软拷贝（`devcmd /dev/g2d stat` 实测
      `blit avg 164ms`、g2dd 进程 >100% CPU），同时新启动的 ocean `g2d_pgl_clear` 探针失败 → portablegl
      在客户端转 CPU 解释器（ocean 进程 99% CPU、无 `pgl_draw`）。已改为 64 项带 pin/LRU 淘汰的 GART 缓存 +
      位图 page 分配器：映射在单次 GPU 提交内 pin、完成后 unpin，空闲项可回收复用；修复后连续 killall ocean
      再启动仍走 GPU（47-49 FPS），g2dd CPU 降到约 3-4%，`devcmd stat` 5s 内 `pgl_draw` 240 次 avg
      4.95ms、`blit` 1474 次 avg 5.5ms（含等 GPU 锁/队列）、`blit_phy` 169 次 avg 8.7ms。
    * 第二根因是 GPU 提交锁自旋：`gpu_submit_lock`/init 锁原用 `usleep(200)`，x86 走
      `proc_nsleep_precise` 的 TSC 自旋尾段，g2dd 多 IPC worker 并发等锁时烧 1-3 核；改为 `usleep(1000)`
      （>200us 走 `SYS_USLEEP` 真正 park）后等锁 CPU 归零。
    * g2dd 的 CPU 回退面：g2dd 自身不做 3D 光栅，`pgl_draw` 仅转 `bsp_g3d_draw`；但有 G2D CPU 回退：
      `bsp_g2d_blt_phy`（1:1）与 `bsp_g2d_blt`（1:1 且 src/dst phy 有效）走 GPU `copy_rect`，其余
      `blt_alpha`(含 `graph_blt_alpha`)、`fill_alpha`、`fill_triangle`、缩放/旋转 blit
      (`dw!=sw`) 以及 src/dst phy 缺失或 GPU 返回失败时回退 `arch_g2d_*` 软件引擎在 g2dd 内 CPU 执行；
      `graph_fill_rect` 仍走 `arch_g2d_fill`（小 fill 为主），旋转/缩放/blur 也仍在 g2dd CPU。修复后
      稳态 5s 统计 `fill=1`、`blit_alpha=5`（avg 2.7ms）、`fill_alpha` 无，CPU 回退已非主导；若后续
      需要进一步压 g2dd CPU，优先把大块 ALPHA 合成/缩放补 GPU shader，并减少每帧 EGL present 的多次
      4K GPU blit（默认未开 `pgl_direct` 时 present + flip + composite 各一次）。
  - g2dd CPU 回退清除与 GPU-only G2D（2026-12-18）：
    * g2dd 不再包含/调用 `arch_g2d_*`，删除 `g2d_cpu_blt`、1:1 blit 的 CPU 尾段拆分和
      `g2dd_blur_staged` 的 CPU staging/copyback；BSP 的 fill/fill_alpha/blt(1:1+scaled)/
      blt_alpha/blt_phy(1:1+scaled)/scale_to/rotate(90/180/270/任意角)/gaussian blur 全部走新增
      gfx1151 compute 内核（`system/libs/bsp/src/g2d_gfx1151_kernels.h`，8 个内核
      fill_rect/fill_alpha/blit_scale/blit_alpha/rotate_quad/rotate_arb/scale_q15/gauss_pass，
      packed karg + 2D dispatch + GART map pin/unmap）。fill_triangle/rotate_phy 等未实现路径直接
      返回 G2D_ERR_NOT_SUPPORTED/FAILED，不再回退 CPU。
    * 语义对齐：fill_alpha/blit_alpha 与 x86 参考同源 div255；scaled blit 用 Q32 step 做
      `sx + floor(x*sw/dw)`；rotate 90/180/270 精确映射，任意角按 ARM Q14 sin/cos inverse nearest
      写入旋转 bbox（框外透明 0）；scale_to 用 Q15 corner-preserving slope（与 g2dtest 精确一致）；
      gaussian 采用两遍分离 Q16 权重（wk1..wk4）+ radius>4 greedy 分解（r6→4,4,2）逐 stage 做 H/V
      pass，逐通道 `(sum+32768)>>16`，与 g2dtest 参考逐位一致。
    * 真机 `g2dtest` 全功能项 PASS：fill_rect/fill_alpha/blit_opaque/blit_scale/blit_alpha/
      rotate_90/180/45/big_rotate_90/45/scale_to/gaussian_blur_r1..r4/r6(composed) 全 PASS、
      无 FAIL/SKIP，`g2dtest summary: PASS (0 failure)`；部署最终镜像后功能段再次全部 PASS。
      性能：小图单次 g2d round-trip 约 1.4ms（fence tick 量化），4K ocean 仍约 47-59 FPS，
      稳态 g2dd CPU 约 3-4%。
    * 最终干净镜像 SHA256 `6d6657d37617b159ff7ac47117dc98236ce29358e5343bd45c048285693b9d3c`，
      已同步 ESP、`/home/tony/aimax-gputest/ROOTFS.IMG`、`/home/tony/ewokos-real-20261217/release/ROOTFS.IMG`。
  - app 启动慢 / xserverd CPU 100% 定位与修复（2026-12-18）：
    * 现象：启动 xapps 等窗口时 xserverd 进程 CPU 100% 持续数秒，随后正常；临时在 xserverd
      的 fcntl/dev_cntl/step/flush 加计时落盘 `/tmp/xs.log`，定位到 `xwin_update_info`
      （XWIN_CNTL_UPDATE_INFO）单次占用 1642ms/2655ms。
    * 根因：`xwin_update_info` 为新窗口分配 4K 的 `ws_g`/`ws_g2`/`frame_g`（约 33MB×3，
      `graph_new_shm` 在 /dev/g2d 存在时使用 SHM_NOCACHE），随后调用 `graph_clear` 清屏；
      `graph_clear` 原实现是 CPU 写首行 + 逐行 memcpy，在 NOCACHE 映射上 100MB 级拷贝耗时秒级。
      xapps 的 `WidgetWin::onRepaint` 对全屏 alpha 窗口清屏也命中同一 CPU 路径（xapps 自身 ~97% CPU）。
    * 修复：`system/gui/libs/graph/src/graph.c` 的 `graph_clear` 在 g2d 可用且为 shm 画布时先走
      `graph_fill_g2d`（gfx1151 GPU fill），不可用才保留原 CPU 路径；重建 libgraph 后重编并批量更新
      rootfs 中 189 个链接 libgraph 的可执行文件（含 xserverd/xwm/statusbar/xlauncher/xapps 等），
      移除 xserverd 临时计时。验证：xapps 启动时 xserverd 仅短暂约 41% 后回落到 0-2%，
      xapps 自身空闲 0%，窗口 `vis:1 rdy:1` 快速出现；不再出现数秒 100% CPU。
    * 最终干净镜像 SHA256 `0e9495810a72b8ab6bf7e0e6fa3c3394ddb322e9135b523fd3afbb225592947f`，
      已同步 ESP、`/home/tony/aimax-gputest/ROOTFS.IMG`、`/home/tony/ewokos-real-20261217/release/ROOTFS.IMG`。
  - GPU clean 接口与 xapps 黑底/xterm 启动慢修复（2026-12-18）：
    * 新增 g2dd GPU raw clean 接口：`G2D_DEV_CNTL_CLEAN_RECT`（追加在枚举末尾）/
      `g2d_clean_req_t`/`g2d_clean_rect()`（g2dclient）→ g2dd `g2dd_handle_clean_rect()`
      → `bsp_g2d_clean()` 使用 gfx1151 `fill_rect` compute 内核按原值覆盖像素（含透明 0/
      半透明，不做 alpha 混合），GART map pin/unmap，无任何 CPU 回退；非 Strix 平台通过
      weak 符号返回 NOT_SUPPORTED（也不回退 CPU）。`devcmd /dev/g2d stat` 增加 `clean` 计数。
    * xapps 黑底根因：上一版把 `graph_clear` 简单转给 `graph_fill_g2d`，color=0（alpha=0）
      按 G2D 语义是 no-op，导致 alpha 窗口画布未清零；xapps 每帧重绘半透明背景累积 alpha
      最终变不透明黑。`graph_clear` 改走 `graph_clean_g2d`（raw 覆盖），恢复透明清零语义。
    * xterm 启动慢根因：`ConsoleWidget::onRepaint` 用 `graph_set` 在 NOCACHE 4K 终端画布上
      CPU 逐像素铺背景（约 6.5M 像素），启动期间 xterm 进程 CPU ~99%、耗时秒级。`graph_set`
      在 shm 画布且 g2d 可用时改走 `graph_clean_g2d` GPU raw clean，小图/非 shm 保留原 CPU。
    * 验证：启动 xapps 时 xserverd 仅短暂 ~9% 后回落到 0–1%，xapps 空闲 CPU 0%；启动
      xterm 窗口快速 `vis:1 rdy:1`，xterm 进程 CPU 约 0–1%（原 99%），`g2d stat` 出现
      `clean` 约 2.3ms/次；最终镜像 SHA256
      `0108b1839b4514479dd188aa302c0e1dd4ef687d7e45e42131aa3490446781cd` 已同步 ESP、
      `/home/tony/aimax-gputest/ROOTFS.IMG` 与 `/home/tony/ewokos-real-20261217/release/ROOTFS.IMG`。
  - 真机迭代方法：EwokOS 的 sshd 偶尔返回 password denied/断连，重试即可；rootfs 内可用
    `scp -O` 直接上传文件到 `/tmp`；但 GPU 运行时同一启动窗口只能初始化一次，换 `g2dd`/BSP 需重启
    Linux 侧重装镜像（`/home/tony/aimax-gputest/install-test.sh reboot`），测完可用 `/bin/bgrun /bin/reboot`
    回 Linux。最终干净镜像已同步 ESP、`/home/tony/aimax-gputest/ROOTFS.IMG` 与
    `/home/tony/ewokos-real-20261217/release/ROOTFS.IMG`（SHA256 `0108b183...`，无 probe、无诊断日志；
    `ocean` 位于 `/apps/opengl/ocean/ocean`，`init.rd` 已加 `g2dd` 启动）。
- **真机 initramfs 自动抓日志测试方法与纪律（2026-12-17 建立，后续上下文压缩后按此执行）**
  - 远程入口：直连 `ssh -o ProxyJump=none -i ~/.ssh/aimax tony@10.91.9.237`（只读/用户态文件），
    以及 `ssh -o ProxyJump=none -i ~/.ssh/aimax ewokbot@10.91.9.237`（`NOPASSWD` sudo；
    由 `create-ewokbot.sh` 创建，公钥与 tony 相同）。EwokOS 真机 SSH 为 `root@10.91.8.162`、
    默认口令，仅在 EwokOS 启动窗口内可连；地址会变，判断前先 SSH 探测，不要沿用历史 IP 或只靠 ping
    （本机 ping 需 Docker 跳板，不能用来判 EwokOS/Linux 状态）。
  - 工件位置（Linux aimax）：`/home/tony/aimax-gputest/`，包含测试镜像 `ROOTFS.IMG`、
    `install-test.sh`（权限脚本）、`restore-linux.sh`、`aimax-guard`、`g3dtest`、`gpuinfo-latest`、
    `g2dd-latest`、`aimax-gpu-test.rd`、`aimax-autoreboot.rd`、`aimax-gputest-init.rd`；当前镜像
    SHA256 与历次备份在 `/home/tony/aimax-gputest/backup-<时间>/`。构建机 `10.91.100.12` 上
    `/data01/tony/ewokos` 产出 `libbsp.a`/`gpuinfo`/`g2dd`/`/tmp/g3dtest`，需用本机
    `~/.ssh/aimax` 拉取后放进测试目录并用 `update-rootfs-file.sh` 定点替换进现有 ESP 镜像副本
    （保留现有网络/GUI/诊断配置，不要用通用 `build.sh system basic` 的纯 basic 镜像直接覆盖）。
  - 测试镜像内容：基于当前 ESP 可启动镜像，加入 `/bin/aimax-guard`（TCO 硬件看门狗，240s 超时、
    30s 喂狗；PM 寄存器偏移必须为 `0xfed80300`，先前漏 `+0x300` 导致 `tco disabled`）、
    `/etc/aimax-autoreboot.rd`（启动 120s 后 `/bin/reboot` 回 Linux）、
    `/etc/aimax-gpu-test.rd`（当前综合回归依次运行 `aimax-gpu-test`、`gpuinfo -C/-L/-M`、
    `audioinfo`、`acpinfo`、`soundd`+`soundtest`+`wavplayer tone.wav/tone441.wav`、
    `soundd /dev/hdmi0 hdmi`+`soundtest /dev/hdmi0`、`tempinfo`、`tempd`+`cat /dev/temp0`、`ecinfo`、`ethinfo`、
    `rtsxinfo`、`npuinfo /usr/lib/firmware/npu.sbin -x`、`btd`+`btctl state/scan/devices`、`btinfo`、
    `ps`，结果写 `/mnt/nvme` 即 Linux `/mnt/ewokos`），
    并把 `/etc/init.rd` 加入三项后台启动。日志：`/mnt/ewokos/aimax-gpu-L.log`、
    `aimax-gpu-test.log`、`aimax-gpu-M.log`、`aimax-gpu-ps.log`、`aimax-gpu-test.done`、
    `aimax-guard.log`、`boot.log`、`ps.log`。
  - 一键安装/一次性启动：`ssh ... ewokbot@10.91.9.237 'sudo -n sh /home/tony/aimax-gputest/install-test.sh reboot'`
    （不加 `reboot` 只安装）。脚本会探测 `sp5100_tco`、备份 ESP/GRUB 到 `backup-<时间>/`、把旧
    ESP `ROOTFS.IMG.bak-*` 移到该备份目录腾空 512MB ESP、写 ESP `ROOTFS.IMG` 与
    `/boot/ewokos/initrd.img`、安装并启用 `aimax-tco-stop.service`（Linux 下次启动加载
    `sp5100_tco` 后对 `/dev/watchdog` 做 magic close `printf V > /dev/watchdog`，才能真正停掉 EwokOS 留下的 TCO；仅 modprobe 不够，曾导致回 Linux 后约 4 分钟被 TCO 复位）、用 `grub-reboot 'EwokOS (GRUB multiboot2)'`
    写一次性 `next_entry`。GRUB 进入 EwokOS 即消费 `next_entry`，复位后默认回 Linux。
  - 测试纪律：每次重启前把上一次 `/mnt/ewokos/` 下 `aimax-*`/`boot.log`/`ps.log` 移到
    `run-<时间>/`，并在安装输出核对 ESP 与 `ROOTFS.IMG` SHA256 一致、`next_entry` 正确、
    `aimax-tco-stop.service` enabled；重启后只用 SSH 探测（EwokOS 约 120s 自动回 Linux，
    内核挂死由 TCO 240s 兜底），不要在 EwokOS 窗口内并发下发重负载命令。先看
    `aimax-guard.log` 确认 TCO 是否 armed，再看 `aimax-gpu-test.log`；若失败先归档日志再改代码。
    紧急恢复：`sudo sh /home/tony/aimax-gputest/restore-linux.sh [restore-image]`。
  - 2026-12-17 实测结论：ESP 镜像更新、GRUB 一次性启动、120s 用户态自动回 Linux 均成功；
    第一轮 `aimax-guard` 因 PM 偏移漏 `+0x300` 报 `tco disabled dec=22 e3=79 ctrl=00000018`；
    修正为 `pm+0x300` 后第二轮已实证 `tco armed dec=f7 e3=e3 ctrl=00000011 timeout=240 pet=30`，
    Linux 下次启动由 `aimax-tco-stop.service` 加载 `sp5100_tco` 成功停表（`Using 0xfeb00000`）。
    GPU 冷启两轮仍报 `compute write timeout`：map 后与 `gpuinfo` 成功日志逐项相同
    （`active=1 rptr=0 wptr=0 pqc=d030890b dbc=60000018 base=801e6200 mqd=1e630000`），
    写 wptr=5 后 `pqc=d030090b`（PQ_EMPTY 被清）、但 `rptr=0` 且 `dbc=0 deq=0 ib=0 cpstat=0`；
    已移除 runtime 额外 KIQ dequeue/reset 块并补全诊断。第三轮对照显示 `gpuinfo -C` 冷启路径
    同样在 `compute_write` 失败（map 后寄存器完全一致、写 wptr 后 `rptr=0/ib=0/dbc=0`），
    而 13:34/13:51 的早期成功日志均带有多余 MMIO 读回/诊断；因此不是 runtime 代码差异，
    而是冷启 WPTR posted write 刷新/时序问题。第四轮在 runtime 与 gpuinfo 的 `cp_wptr_write`
    中加入 `CP_HQD_PQ_WPTR_LO` 回读刷新后再跑 runtime 冷启 + `gpuinfo -C` 对照。
    DMUB 固件解析、PSP `GFX_CMD_ID_LOAD_IP_FW type=51` 装载、DMCUB 窗口/复位初始化与
    `SCRATCH0=0x83` 自动加载均已在真机通过（详见上文 P3 条目），DMCUB 邮箱命令验证见后续日志。
    注意同一启动窗口内 runtime BSP 与 gpuinfo 只应有一个做冷启 GPU 初始化；当前镜像脚本按
    runtime-first 运行。

- 已开始 P0：修正 `kernel/bsp/x86_bootinfo.h` 的 EFI 类型分类，
  `kernel/scripts/test_efi_memory_host.py` 对照主线常量并验证可分配页集合；宿主测试通过。
- P0 UEFI 回归新发现并修复：NVMe BAR 低 32 位为零时不能判为未分配，
  以完整 64 位地址决定是否有效；现场 BAR0 为 `0xC000000000`，host 回归通过。
  新 P0 制品的 32 核 UEFI/NVMe 回归已通过：全部核进入调度、登录/文件读写正常，
  131 次 FLUSH 均有成功完成记录，宿主 ext3 工具读回数据一致；这不是最新真机验收。
- 已开始 P5 读卡器批次：修复 ACMD41/DMA/transfer-end 的 unsigned 计数误判，
  HAIMR 读写失败立即传播，失败停止 DMA，END/CRC16 验证成功前不复制读数据；
  `kernel/scripts/test_rtsx_host.py` O0/O2 各 97 项 ASan/UBSan 回归及真实头文件编译通过。
  2026-12-18 真机新增 `rtsxinfo` 直接调用 `bsp_rtsx_init()`：当前卡槽无卡时返回
  `rc=-1 blocks=0 blk_size=512` 且进程正常退出，证明驱动无卡超时路径不会挂死；真机卡读写仍待插卡。
- P5 HDA 真机起步（2026-12-18）：新增 `system/drivers/audioinfo/audioinfo.c`，通过 PCI BAR0
  （1002:1640 -> `0xa0348000`，1022:15e3 -> `0xa0340000`）复位两路 HDA 控制器并用 Immediate
  Command（IC/IR/IRS，PIO）发送 codec 参数查询，避免先实现 CORB/RIRB DMA 即可验证 verb 通路。
  真机 `gctl=00000001/statests=0001`，两路 codec 读出：
  `1002:1640` -> `vendor=1002aa01 rev=00100900`、FG node=1/10 个子节点、子系统 verb `0x00aa0100`；
  `1022:15e3` -> `vendor=10ec0245 rev=00100001`、FG node=1/36 个子节点、子系统 verb `0x1f660105`，
  与 Linux `codec#0` 完全一致。ALC245 11 个 Pin Complex（0x12/13/14/17/18/19/1a/1b/1d/1e/21）的
  默认配置全部一致（如 0x12=90a60130、0x17=90170110、0x19=04a19040、0x21=04214020），
  证明裸机侧已打通 HDA 控制器与 codec verb 枚举。随后真机验证两路 PCM DMA 播放路径：
  按 GCAP 捕获流数算出首个 playback stream index=4、stream tag=5、SD 寄存器基址 `0x100`，
  在驱动私有低地址 DMA 缓冲建立 16×4KB BDL 与 48kHz/16bit/stereo sine 数据，配置
  ALC245 speaker（DAC 0x03 -> pin 0x17, conn sel=1）与 headphone（DAC 0x02 -> pin 0x21,
  conn sel=0）的 power D0、stream format `0x11`、stream id `0x50`、amp unmute/OUT/HP/EAPD，
  读回 `fmt=0011 conv=0050 pc=0040/00c0`；启动后两路 `SD_LPIB` 从 0 连续推进到 0xFFF4 并回绕，
  `SD_STS=0x24`（FIFO ready + completion），停止后流寄存器清零，证明 HDA 控制器 DMA 引擎、
  可听扬声器输出与 IRQ/CORB-RIRB 路径仍可后续补齐。随后新增 `soundd` 守护进程实现 EwokOS
  `/dev/sound0` PCM dev_cntl 协议（`0xF0` 参数/`0xF2` prepare/`0xF3` buf_avail，write 写入
  64KB BDL ring），在真机由 `ipcserv` 启动后：
  - `soundtest` 打开 `/dev/sound0`，HW rc=0、prepare rc=0，avail-pre=-32（EPIPE）、
    avail-post=65536，写入 32768B 后 stats 显示 `running=1 written/consumed/lpib` 从 38664
    持续推进到 lpib 回绕（11560），协议路径完整；
  - 既有 `/bin/wavplayer /usr/tone.wav` 成功解析 48kHz/16bit/stereo WAV，日志显示
    `pcm_write() size:192000`，soundd 在约 1 秒内按 ring 余量分批写入 192000B
    （每次 ~2248B 受 LPIB 回绕驱动），最终 `main() end pcm_close()`，soundd 保持运行；
    真机 DAC/pin 播放通路与现有音频应用栈首次端到端跑通。随后把 HDA 流格式扩展为
    16-bit/stereo 的 8k/11.025k/16k/22.05k/32k/44.1k/48k/88.2k/96k（SET_STREAM_FORMAT
    高字节按 16-bit payload 编码进 verb 低字节并正确写 SD_FORMAT），真机再播
    44.1kHz 1s WAV（176400B）同样完整流式播放并正常结束。
    2026-12-18 捕获路径真机打通：先以 Linux 侧活体寄存器取证确认本机 AMD HDA 的流描述符
    顺序与常见“output 在前”假设相反——Linux ALSA 播放占用 `0x100/tag5`，录制占用
    `0x80/tag1`（GCAP `0x4401` 的 4 条 input 描述符在 0x80..0xFE，playback 从 0x100 起）；
    临时改成 0x80/tag1 播放时 `audioinfo` LPIB 恒为 0，恢复 `sd=0x100/tag5` 后 LPIB 正常
    推进（`maxlpib=65528/65480`、`conv=0050`）。`soundd` 新增捕获流（`/dev/sound0` 控制
    `0xF4` start、`0xF5` stop、`0xF6` 返回 running/LPIB + 2048B ring 快照），配置 ALC245
    内部麦克风路径：AFG/ADC/mixer/pin power D0、pin 0x12 IN、mixer 0x23 仅 input4(0x12)
    unmute、ADC 0x08 amp-in unmute、format 0x0011、converter stream tag1，并将输入流
    descriptor 设为 `0x80/tag1`。真机 `soundtest` 同时验证录放：捕获 ambient 快照
    `lpib=28876 min=-173 max=-160 mean=-165 rms=165`，播放 440Hz tone 期间快照
    `lpib=45356 min=-106 max=-95 mean=-101 rms=101`（非零 ADC 样本持续 DMA，与 Linux 同类
    内部麦克风 DC 偏置特性一致）；同时播放 `stats1 written/consumed/lpib=54096`、
    `stats2=92528/92528/26992`，随后 `wavplayer` 48kHz 192000B 与 44.1kHz 176400B 均
    `main() end pcm_close()`。另为 `/dev/sound0` 增加 `read()` 捕获读取（按 LPIB 累计
    `_cap_written` 并从捕获环形缓冲返回样本），`soundtest` 真机 `cap-read n=2048`、
    `samples=1024 min=-3462 max=171 mean=-1559 rms=1861`，捕获流用户态读路径通过。
    同时对照 Linux 两路 HDA（1022:15e3/1002:1640）寄存器确认 GCAP 字段与描述符布局：
    `gcap=0x4401`（ALC245）有 4 条 input/4 条 output 描述符，input 从 `0x80` 起、output 从
    `0x80 + ISS*0x20 = 0x100` 起，Linux playback 使用 `0x100/tag5`、capture 使用 `0x80/tag1`；
    `gcap=0x4001`（AMD HDMI）input=0、output=4，描述符全部从 `0x80` 起、首 output `tag1`。
    `soundd`/`audioinfo` 已按 `in_streams=(gcap>>8)&0xf` 计算；期间误把 playback 放到
    `0x80/tag1` 时 LPIB 恒为 0，是判定描述符方向的有效反例。
    2026-12-18 再补 HDMI codec 播放：`1002:1640` 的 codec `1002aa01` 有 5 组 Audio Output
    0x02/04/06/08/0a 与 Pin 0x03/05/07/09/0b 固定配对；Linux ALSA 实测 `hw:0,3/7/8/9` 分别
    使用 converter 0x02/04/06/08（stream tag1）。`audioinfo` 新增 HDMI 播放路径：复位控制器后用
    `sd=0x80/tag1`，配置 AFG/converter/pin D0、pin 0x03 OUT、converter format `0x0011` 和 stream
    tag1，BDL 16×4KB 48kHz/16bit stereo 正弦数据；真机读回 `fmt=0011 conv=0010 pc=0040`、
    LPIB 连续推进并回绕（`maxlpib=65184 end=28148 ok=1`），ALC245 speaker/headphone 播放与
    `soundtest` 捕获同轮回归通过。2026-12-18 再补 `soundd` HDMI 实例与 BDL 修复：
    `soundd /dev/hdmi0 hdmi` 第二参数选择绑定 `1002:1640`/codec `1002aa01`（converter 0x02 ->
    pin 0x03），复用 `/dev/sound0` 的 PCM dev_cntl/write 协议；`soundtest` 支持传设备路径并在
    hdmi 路径跳过 capture。真机双实例并存：HDMI 实例 `hw hdmi gcap=4001 in=0 sd=80 tag=1
    bdl=03fd8000`，48kHz 写入后 `stats1 written/consumed/lpib=54040`、
    `stats2=92472/92472/26936`；ALC 实例播放/捕获同轮通过。调试发现 `stream_prepare()` 在
    流复位后没有重新写 SD_BDPL/BDLPU，读回 `bdl=0`，HDMI 控制器因此清掉 RUN 位
    （`ctl=0x10100000`、LPIB=0）；改为流复位后按 `_bdl_pa` 重写 BDL，修复后
    `ctl=0x20100002`、`sts=0x20`、LPIB 正常推进，该修复也补齐了 ALC 播放流复位后的 BDL
    重装。另给 `hda_hw_init()` 的控制器复位/codec 检测加重试（audioinfo 先运行后首次 soundd
    初始化偶发失败会令 `cap-start rc=-1`），综合回归复验 ALC 捕获、ALC/HDMI 双 soundd、
    48k/44.1k wavplayer 与 GPU/NPU/BT 等全部通过；当时仍未做可听输出人工确认、IRQ/CORB-RIRB 与
    HDMI/DP 显示侧音频。2026-12-18 补齐 `soundd /dev/hdmi0` 的 DCN 显示侧音频（DP 侧仍待接入）：在 `configure_codec()`
    之后通过 `bsp_amdgpu` discovery(hw_id 271) 取 DCCG/base2 段，读取 EDID 首选 DTD 像素时钟
    （真机 533.12MHz，fallback 时参考已有 ACR），按 Linux DCN35 顺序写入 DCCG `AUDIO_DTO_SOURCE=0`、
    `DTO0_PHASE=240000`、`DTO0_MODULE=pclk100Hz=5331200` 及 `AUDIO_DTBCLK_DTO=0`；写入 Azalia
    endpoint1 `CHANNEL_SPEAKER=0x00010001`（FL/FR+HDMI connection）、`AUDIO_DESCRIPTOR0=0x7f077f01`
    （2ch LPCM 32k..192k）、其余 descriptor 清零、`SINK_INFO0` 取 EDID mfg/product，
    `HOT_PLUG_CONTROL` 置 `AUDIO_ENABLED(bit31)`；再配置 AFMT1 `AFMT_MEM_PWR_DIS`、
    `DIG1_AFMT_CNTL.AFMT_AUDIO_CLOCK_EN=1`、channel enable=3、60958 L/R+2..7 通道映射、
    `AFMT_AUDIO_SRC_CONTROL=1`、`AFMT_AUDIO_PACKET_CONTROL=0x04000801`、`AFMT_INFOFRAME_CONTROL0`
    更新；DIG1 置 `HDMI_NO_EXTRA_NULL_PACKET_FILLED`（`HDMI_CONTROL=0x1001f`）、
    `HDMI_VBI_PACKET_CONTROL=0x31`、`HDMI_INFOFRAME_CONTROL0=0x10`、INFO line=2、`HDMI_GC` 清
    AVMUTE、`HDMI_AUDIO_DELAY_EN=1`、ACR auto_send/N_MULTIPLE=1 以及 32/44.1/48kHz N/CTS
    （533.12MHz 走 fallback: CTS=533120，N=4096/6272/6144）。真机回归 `soundd /dev/hdmi0` 日志
    `dcn hdmi audio db=34c0 dccg=c0 pclk10=53312 cts=533120/533120/533120
    n=4096/6272/6144 acr48=82280000 hdmic=0001001f afmt_ctl=04000801 afmt_clk=00000101
    az25=00010001 az28=7f077f01 az54=80000000 dto_src=00000000 dto_mod=00515900`，与 Linux 侧
    `/dev/mem` 实测逐项一致；HDMI `soundtest` stats 两次回绕（`written=93312 lpib=27776`），
    ALC 播放/捕获与其余综合回归同轮通过。仍未做可听输出人工确认、DP 音频及 CS35L41。另尝试实现 CORB/RIRB DMA：按 Linux 读回的基址/大小/
    控制寄存器值初始化并复位 CORB/RIRB 指针后，CORB 命令能被控制器取走（`CORBRP` 前移到 1），
    CORBLBASE/RIRBLBASE 回读与写入的 `03f47000/03f47800` 等一致；但 `RIRBWP` 始终为 0、
    RIRB 缓冲无响应（`rirb0=ffffffff`；试过 RIRBCTL `0x01/0x02/0x03` 与 INTCTL
    `0/0xc0000000` 组合，以及先写基址再复位指针并清除 PCI Command 的 Interrupt Disable 位）；
    随后反汇编本机 Linux `snd-hdac-core` 的 `snd_hdac_bus_init_cmd_io`，按精确顺序复现
    `CORBRP` 复位（写 0x8000 等 bit15 置位、写 0 等归零）、`CORBCTL=2` 先于 RIRB 配置、
    RIRBCTL=2 以及末尾置 `GCTL.UNSOL(bit8)` 后，仍为 `rp=1/wp=1/rirbwp=0`、RIRB 无响应，
    未定位到缺失步骤；已撤除该失败探测代码，当前 HDA 命令仍走 PIO Immediate Command，
    CORB/RIRB 与 IRQ 留待后续。2026-12-18 重新按 Linux `snd_hdac_bus_init_cmd_io` 补齐遗漏的
    `CORBSIZE=0x02`/`RIRBSIZE=0x02` 与 `RINTCNT=1`（以及完整 `CORBRP` 复位、`CORBWP=1`
    写入后等待 RIRBWP）后，`audioinfo` 真机验证 CORB/RIRB DMA 成功：HDMI 控制器
    `corb base=03f59000/03f59800 ctl=02/03 size=42/42 rp=1 wp=1 rirbwp=1 r1=1002aa01/0`，
    ALC 控制器 `base=03f6d000/03f6d800 ... r1=10ec0245/0`（响应位于 RIRB 条目 1）；
    CORB 命令提交、RIRB 回写与轮询读取链路已打通；随后 `soundd` 的 `hda_verb`/`hda_verb16`
    改用 CORB/RIRB（失败时回退 PIO Immediate Command），真机双实例日志 `hw alc ... corb=1`
    与 `hw hdmi ... corb=1`，ALC 播放/捕获与 HDMI 回绕回归均通过，HDA IRQ 尚未启用。另新增 `system/drivers/cs35info`：经 ACPI DSDT `AMDI0010:01`
    `_CRS` 确认控制器基址 `0xfedc3000`、pclk 150MHz，按 DesignWare I2C 时序
    （SS HCNT/LCNT=642/749、CON=0x63、FIFO 128）初始化并读取 DSDT 中 `CSC3551` 两个
    I2C 地址 `0x40/0x41`。真机控制器 `COMP_TYPE=44570140`、`COMP_VERSION=3230322a`、
    `COMP_PARAM1=007f7fae`（tx=128/rx=128），但两路地址探测均 `TX_ABRT_SOURCE=03800001`
    （`ABRT_7B_ADDR_NOACK`）。随后从 DSDT `SPKR._CRS` 解出三条 `\_SB.GPIO` GpioIo 描述符
    （pin29 与 pin139 两条；`_DSD` `reset-gpios` 引用 index0、`spk-id-gpios` 引用 index1），
    在 `cs35info` 映射 `AMDI0030:00`（`0xfed81000` 页 + `0x500`，注意 `SYS_MEM_MAP_NOCACHE`
    按页对齐物理地址），将 GPIO29（寄存器 `0xfed81500+29*4`）拉低后置为输出高 `0xf50000`
    释放 CS35L41 复位；真机日志 `gpio29 before=00d50000 after=00f50000`，地址 `0x40/0x41`
    均读出 `devid=00035a40 revid=000000b2`（与 Linux CS35L41 B2 一致）。首笔 `0x40` 读仍返回
    `abort=03800001`，重试后成功。随后在 `cs35info` 加入 DesignWare 4B 大端寄存器写事务并按
    Linux `cs35l41_reset_and_boot`/`cs35l41_test_key_*` 验证：两路 `reset_wr=0 boot=0
    sts4=00000003 sts3=20000000 key=0/0 lock=0/0 otpid=00000008/00000008 rc=0/0`，
    证明 I2C 写、软复位、OTP 启动完成、test-key 解锁/上锁与 OTPID 读取均正常。随后在
    `cs35info` 与新增 `system/libs/bsp/src/bsp_cs35l41.c` 中移植 B2 errata、OTPID=8 的
    OTP unpack、内部 boost 系数（`coeff=0x4932`、`slope=0x7500`、`peak=0x4a`）、no-DSP
    PLL/ASP/时钟路由与 `PWR_CTRL2.AMP_EN=1`，再执行 `global_enable` 并轮询 `PUP_DONE`：
    真机两路均 `errata=0 otp=0 bst=0 play=0 gen=0 sts1=01400000 pwr1=00000001 pwr2=00000021`，
    随后 unmute（`AMP_DIG_VOL_CTRL=0x8000`、`AMP_GAIN_CTRL=0x84`）。`soundd` ALC 实例在
    `stream_prepare` 中先配置 ALC245 codec 并启动流，再调用 `bsp_cs35l41_init()`（提前到
    `hda_hw_init` 会因无流时钟而 `PUP_DONE` 失败，真机 `sts1=00400000 gen=-1`）；接入后
    真机日志 `cs35l41: initialized 2 amps at 0x40/0x41`、`soundd: cs35l41 init rc=0`。
    Linux `alc269.c` 的 CS35L41 I2S 说明确认 ALC245 仅在 pin 0x17 使能时为两颗经 I2S
    供声的 CS35L41 提供时钟；`soundd` 的 ALC 路径已先写 pin 0x17 并使能流，再初始化
    放大器，AMP 的 no-DSP 路由（`DAC_PCM1_SRC=ASPRX1`、48kHz/3.072MHz BCLK、24-bit）
    与 Linux `cs35l41_hda_config` 一致。2026-12-18 另将原 no-op 的 `bsp_gpio.c` 实现为
    AMD `AMDI0030` GPIO/pinctrl（`0xfed81500`、256 pin、4B stride；bit16 PIN_STS、
    bit20/21 pull up/down、bit22 OUT_VAL、bit23 OUT_EN，按页面映射 `0xfed81000+0x500`），
    CS35L41 BSP 与 `cs35info` 改走 `bsp_gpio_init/config/pull/write/read`；真机日志
    `cs35l41: gpio29 reset_low/high=0/1 spkid139=1` 与
    `cs35info: gpio29 reset_low=0 high=1 spkid139=1`（与 Linux `SPKID: 1` 一致），
    双路 I2C/errata/OTP/boost/global enable 与 `soundd: cs35l41 init rc=0` 回归通过。
    另新增用户态 `/dev/gpio0` 服务 `system/drivers/gpiod`（READ/WRITE/CONFIG/PULL 命令）
    与 `gpiotest`：真机 `gpiotest: read139 r=0 v=1 pin29 lo=0 hi=1`、`ok=1`
    （GPIO139 speaker-ID 读 1，GPIO29 输出翻转读回 0/1），ps 中 gpiod PID342 常驻。
    `soundd` 增加 `close` 回调：断开时对 CS35L41 写入 mute 序列并停止 HDA 播放/捕获流，
    下一次 `stream_prepare` 重新 unmute（`bsp_cs35l41_set_mute`，仅状态变化时日志）；真机
    boot.log 可见 `cs35l41: muted`/`cs35l41: unmuted` 围绕 music/HDMI 测试切换，回归中
    `soundtest` 捕获在 tone 窗口出现 `zc=52 hz=1218`（此前为全稳态静音，进一步声学验收仍需
    人工/外部麦克风确认）。2026-12-18 进一步在 `cs35info` 实现 CS35L41 HALO DSP 固件
    加载原型：DesignWare I2C block write/read（按 4B register + payload burst，TX/RX FIFO
    流控）、解析 WMFW 头部/40B halo id/2 个算法头、写 XM/YM/PM packed 区域（XM base=0x1fa、
    `n_algs=2`）、按 WMDR 块写 YM packed/unpack 系数、配置 HALO MPU 锁并启动 DSP core；
    固件文件已注入 rootfs `/usr/lib/firmware/cirrus/`。真机两路均输出
    `dsp amp0/1 wmfw=0 algs=2 coeff=0 start=0 mbox2=00000000 pause=1`，即 core 启动后
    mailbox 状态 RUNNING(0)，发送 `DSP_VIRT1_MBOX_1=PAUSE(1)` 后收到 `PAUSED(1)`，证明默认
    DSP 固件在双功放上真正运行。2026-12-18 已将该 DSP 加载与 mailbox 流程集成到
    `bsp_cs35l41`（`cs35_dsp_load` + `cs35_play_setup(addr, use_dsp)`）：两路功放初始化时
    加载 HALO 固件并 PAUSE，再切 DSP 路由（`SP_HIZ=3`、`DAC_SRC=0x32`、`ASP_TX3/4=0x28/29`、
    `DSP_RX5/6=0x28/29`、`SP_ENABLE=0x10001`、`PWR_CTRL2=0x3001`）后 mailbox RESUME；
    `bsp_cs35l41_set_mute` 在 mute/unmute 时同步发送 PAUSE/RESUME。真实构建后注入
    `soundd` 回归：boot.log 两路均输出 `cs35l41: dsp 40/41 wmfw=0 algs=2 coeff=0
    start=0 mbox2=00000000 pause=1`、`cs35l41: initialized 2 amps`、`soundd: cs35l41
    init rc=0`，随后 `cs35l41: muted`/`unmuted` 与 `soundtest` 播放 LPIB 持续推进。
    `bsp_cs35l41` 现对 PAUSE(1)/RESUME(2) 每次都等待 `MBOX2` 到达期望状态（PAUSE=1、
    RESUME=0），超时输出 `dsp xx pause/resume timeout`；本次回归无超时。WMFW `0xf2` 块
    经与 Linux `cs_dsp_parse_coeff` 对照为算法控制元数据（仅描述控制项，不包含需写入
    DSP 内存的默认值数据），播放不需额外写默认值；人工可听输出验收仍待完成。
- P5 ACP PDM 真机通过（2026-12-18）：`acpinfo` 映射 `1022:15e2 rev70` BAR0，先按 Linux
  ACP70 流程完成 power_on（`0x1028` 状态、`0x1024=0xffffffff`）与 soft reset（`0x1000`
  置 1 等 `0x00010001` 后清 0、`0x1004=1`、`0x1014=0`）；再按 Linux `config_pte_for_stream`/
  `config_acp_dma` 配置 ATU：`0xc00=2/0xc04=0x83800000/0xc08=2/0xc0c=0x83804000/
  0xc20=2/0xc24=0x83800000/0xc40=1`，并在 ACP SRAM scratch 偏移 `0x16000` 写入 DMIC PTE
  表（每页 8B：低 32 位物理地址、高 32 位|bit31；ring 10 页）；PDM prepare 按 Linux 写
  `0x2c60=7`、`0x2c5c|=0x18`、`0x2c28=0`（2ch）、`0x2c2c=2`，ring 地址改写成 ACP 侧
  DMIC 窗口 `0x4c00000`（而非系统物理地址），`0x2c10=0x9600`、`0x2c20=0x1e00`，再写
  `0xc40=1`；启动写 `0x2c04=1/0x2c08=1` 并等 DMA 使能位 bit1。真机读回 `run
  pdm=1 dma=3 rb=4c00000 sz=9600 lnk=95d0 lin=95c0 wm=1e00 ch=0 c2c=2 c40=1 c00=2
  c04=83800000 c08=2 c0c=83804000 c20=2 c24=83800000`；ring 预填 `0xAA` 后扫描
  `dmawrite bytes=38400 first=0 nz32=9600 first4=80000000 80000000 80000000 80000000`，
  停止后 `pdm=0/dma=0/counters=0`。样本值 `0x80000000` 与同机 Linux `hw:2,0` PDM 捕获稳态
  一致（Linux 首读偶现瞬态值，后续均为 `-2147483648` 常量；EwokOS 读到的即该稳态），因此
  DMA/PTE 通路已打通，但真实 DMIC 声学输入尚未验证；`acpinfo` 已重新加入综合回归脚本。
  2026-12-18 新增 `system/drivers/dmicd`（`/dev/dmic0` 只读捕获服务）和 `dmictest`，按
  soundd 的 PCM capture 协议提供 `CAP_START/CAP_STOP/CAP_SNAPSHOT/read/stats`；真机日志
  `dmicd: ready bar=00000000a0300000 rev=70 ring=04189000 size=38400`、
  `dmictest: cap-start r=0 rc=0`、`snap1 ... lpib=e4a0 ... samples=1024` 全 0（按
  `0x80000000` 无符号中心转 S16）、`read n=2048`、`stats ... produced=38400 consumed=2048
  lin=17ec0`，证明 ACP PDM 采集已进入 sound 设备层并可被用户态连续读取。2026-12-18 将
  `dmicd`、`powerd` 写入 rootfs `/etc/init.rd` 自动拉起（真机 ps：`dmicd` PID134、`powerd`
  PID138）；并修复 `dmic_start()` 未重写 ACP PTE/ATU 导致被其他 ACP 使用（如 `acpinfo`）
  后读到零页的问题：每次 start 先 `acp_init()` 再 `config_pte()`。复验
  `snap1/snap2 samples=1024` 均为中心 0、`stats lin=17f00`；同时 `soundd` 仅在首次
  `bsp_cs35l41_ready()==0` 时打印一次 `soundd: cs35l41 init rc=0`。另在综合脚本中并发
  运行 `wavplayer /usr/tone.wav &` 与 `dmictest` 尝试声学回环，ACP DMIC 仍为全 0
  （`aimax-dmic-acoustic.log`），真实 DMIC/扬声器声学路径仍未验收。
- P5 SMN 温度读取真机通过（2026-12-18）：新增 `tempinfo`，通过 AMD Data Fabric host bridge
  `00:00.0` PCI config `0x60/0x64` 间接访问 SMN 寄存器 `0x00059800`（k10temp 的
  ZEN_REPORTED_TEMP_CTRL_BASE，`(raw >> 21) * 125mC`，range/Tj 位命中时 `-49000mC`）。
  真机 `raw=0x7a0b0000`、计算 `Tctl=73.000C`（两次读取一致）；同轮返回 Linux 后 hwmon
  k10temp 空闲读数 `49.750C`，差异与 EwokOS 测试窗口内 GPU compute/音频播放负载升温及
  重启冷却相符。SMN 访问通路已打通，后续可将温度接入 powerd/sensor 接口并继续 EC/风扇/PMC。
  2026-12-18 EC 取证起步：新增 `system/drivers/ecinfo`，经 `bsp/x86_pio.h` 直接操作 ACPI EC
  端口 0x66/0x62（等 IBF 清、写 0x80+地址、等 OBF 读数据），真机只读完整 256B EC RAM：
  `ecinfo: status=00 read=256`，0x00 起配置字节与 Linux 加载 `ec_sys` 的 `/sys/kernel/debug/ec/ec0/io`
  快照一致；Linux 侧 CPU 满载前后对照显示 0x37/0x38（0x14→0x26）与 0x62/0x70
  （0x2d→0x4f）随温升变化。进一步同时读取 Linux k10temp 确认 0x62/0x70 与 Tctl 同步
  （空载 49/49°C，满载 78→82→84→85°C），0x37/0x38 为另一路温升滞后传感器；
  EwokOS `ecinfo` 已解码 `tctl_ec`/`aux_temp`，同轮 `tctl_ec=77°C (0x62=0x4d/0x70=0x4e)`、
  `aux_temp=40°C (0x37/0x38=0x28)`，与 `tempinfo` SMN Tctl=78.125°C 一致。
  长时间负载采样同时确定 `0x76/0x77` 与 `0x78/0x79` 是两路大端 16 位风扇 RPM：
  Linux `ec_sys` 空载约 1019/990 RPM，满载逐步升至约 2218/2171 RPM；`ecinfo` 已解码
  `fan1_rpm`/`fan2_rpm`，真机回归输出 `fan1_rpm=1863 fan2_rpm=1836`。风扇 PWM 控制写语义
  尚未确认，未执行任何 EC 写操作。随后新增 `system/drivers/tempd` 用户态 vdevice，导出
  `/dev/temp0`：读取时通过 SMN `00:00.0 0x60/0x64` 取 CPU Tctl，并通过 EC 读
  `0x37/0x38/0x62/0x70/0x76/0x77/0x78/0x79` 取辅助温度/EC Tctl/两路 RPM，输出文本快照；
  已将该服务写入 rootfs `/etc/init.rd`（在 ramfsd 之后自动拉起），真机综合回归中
  `/dev/temp0` 无需脚本手动启动，`cat /dev/temp0` 得到
  `tctl_mc=75875 ec_tctl=75 aux_temp=39 fan1_rpm=1935 fan2_rpm=1898 ec=1`，与同轮
  `tempinfo` `raw=7ccb0000 tctl=75.750C` 一致。2026-12-18 另将 `powerd` 从固定 100%
  改为读取 ECWR（0x80，AC 在线 bit0、电池存在 bit1；本机 0x80=0x01）并保留
  valid/AC/battery% 三字节协议；新增 `powerinfo` 真机日志
  `powerinfo: n=3 raw=00 01 00 valid=0 ac=1 batt=0`。电池容量读取路径（EC 0x88/0x8f）
  因本机无电池硬件未验收。2026-12-18 已修正状态栏无电池显示：`PowerInfo` 读取
  power0 的 present/ac 后，无电池时不再画成 0% 空电池，而是在电源指示区绘制绿色 `AC`
  （无 AC 或未读到为 `--`），有电池时仍沿用充电/电量绘制；新 statusbar 已注入 rootfs，
  真机综合回归 ps.log 中 `/bin/x/statusbar` 正常运行无崩溃。状态栏随后新增 `TempInfo`
  每 4 个 timer tick 读取 `/dev/temp0` 解析 `tctl_mc=` 并显示整数摄氏度（如 `76C`，无数据
  为 `--C`）；新 statusbar 再次注入回归，ps 中 `/bin/x/statusbar` 正常常驻。`powerd` 已随 rootfs
  `/etc/init.rd` 自动启动（真机 ps PID138）。2026-12-18 新增 `system/drivers/rtcinfo`，直接经
  x86 CMOS 端口 0x70/0x71 读取 PNP0B00 RTC（等待 UIP、处理 BCD/24h/century 0x32 与 epoch
  转换），真机 `rtcinfo: utc=2026-12-18 03:20:48 epoch=1797564048 century=14 status_b=02`
  与 Linux `/sys/class/rtc/rtc0`（rtc_cmos）及日志文件 mtime `03:20:48 UTC` 完全一致。
  已将 CMOS RTC 读取移植进 root `timed`（x86 分支）作为启动初始时间来源/离线回退：
  真机 `timed: seeded from rtc epoch=1797564318`，随后 `rtcinfo` 为
  `utc=2026-12-18 03:25:59 epoch=1797564359`，`/bin/date` 通过 `/dev/time` 输出
  `2026-12-18 11:25:59 CST-8`（TZ=CST-8，与 UTC 差 8 小时一致）。
- P1 RTL8125 rtl_nic 固件下载路径真机通过（2026-12-18）：从 Linux `/lib/firmware/rtl_nic/rtl8125b-2.fw.zst`
  解压为 3328B 原始固件并注入 rootfs `/usr/lib/firmware/rtl_nic/rtl8125b-2.fw`；真机
  `r8125: phy id 001c:c840 xid 641`、`r8125: RTL8125B PHY config`、
  `r8125: applying rtl_nic firmware rtl8125b-2.fw (800 actions)`，随后 MAC 上电、
  `DHCP IP: 10.91.8.162`/`DHCP GATEWAY: 10.91.8.1` 正常，证明固件解析/校验/OCP 写入
  与 PHY 配置链路可用。另修正 `r8125_poll()` 溢出日志把 `_rxq_count` 误作 overflow count
  打印的问题，改为 `rx status=%08x ovf=%u rx=%u drops=%u q=%d` 并真机复验：
  `r8125: rx status=00000011 ovf=1 rx=620 drops=0 q=2`；单次 RxOverflow 状态被记录并清除，
  DHCP 正常。
- P1/P5 AQC113 真机初始化与 MAC 对照通过（2026-12-18）：新增 `ethinfo` 直接调用
  `aqc113_init()/aqc113_read_mac()/aqc113_poll()`；真机 `aqc113_init rc=0`，读回 MAC
  `70:70:fc:0b:e5:b5` 与 Linux `eno1` 完全一致，`can_write=1 pending=0`，poll 后仍正常。
  Linux 侧 `eno1 carrier=0`（AQC113 网口当前未接网线，联网流量在 RTL8125 `enp196s0`），
  因此链路起链、ARP/DHCP、双向流量与环回/背压验收需等有线接入 AQC113 口后再做。
  随后从本机 Linux `atlantic.ko` 反汇编确认 MAC 系统环回寄存器：`TPB 0x7000 bit6` 与
  `RPB 0x5000 bit6`（另有 tpo/rpf 数据包环回与 net 环回位）。BSP 新增
  `aqc113_set_loopback(0/-1)`（保存/恢复原寄存器值），`ethinfo` 在无网线条件下构造
  Ethernet 帧发送并轮询回收：真机 64B 首轮 `sent=64 pending=1 read=64 ok=1`，随后扩展为
  64/256/1024/1500B 四档帧和跨 TX ring（16 项）/RX ring（64 项）回绕的连续 80 帧环回，
  结果 `loop size=64/256/1024/1500 ok=1`、`loop burst=80/80 ok=1`，逐字节一致，
  证明 AQC113 TX/RX descriptor ring、DMA、大帧与描述符回收数据通路可用；数据包/net 环回
  模式未通过，已从测试中移除。链路/ARP/DHCP 与真实对端流量仍需接网线验收。
- P5 蓝牙异步基础已接入：EP0 完成未收取时保留 bounce reservation，失败不复用 DMA arena；
  WMT 每 tick 至多一次提交/收取，固件读取线程用双持有引用隔离拔出/晚到结果。
  校正 raw WMT event 为 `0xe4`，完成 reset option 写入与 FUNC_CTRL ACK 后才置 ready。
  EP0 O0/O2 各 89 组、WMT 状态机各 288 例、编解码各 107150 例、集成生命周期各 191 例通过；
  全部为生产代码宿主 ASan/UBSan，另有真实头编译和完整 BSP/usbhostd ELF 链接，不代表真机蓝牙通过。
  2026-12-18 真机推进：解除 `bsp_usb_bt_probe()` 的早期禁用返回并把 BT 日志统一到 slog；
  `usbhostd` 枚举认领 `0e8d:0717`（dev=2, root=5），`btinfo` 通过 `/dev/hid0` 的
  `USBHCI_CMD_INFO/DIAG` 读到 `chip=7925 fw=4200 flavor=0`，
  `name=mt7925/BT_RAM_CODE_MT7925_1_1_hdr.bin`；真机首个 WMT PATCH_DWNLD 探测回包为
  `e4 05 02 01 01 00 ff`，即 UNDONE 用 `flag=0xff` 表示，按 Linux btmtk 语义修正解码器
  （flag==2 DONE、==1 PROGRESS、其余 UNDONE）后固件下载流程跑通，`btinfo` 读回
  `claimed=1 ready=1 busy=0 stage=12(READY)`，boot.log 记录 `btmtk: firmware and protocol enabled`。
  下一步是 btd/HCI 交互与蓝牙输入设备扫描验证。
  2026-12-18 同轮进一步启动 `btd /dev/bt0`：bsp_bt_init 通过 `/dev/hid0` 的
  `USBHCI_CMD_SETUP/INFO` 握手成功后，btd 完成 HCI Reset、固件/控制器配置，
  boot.log 记录 `bluetooth sec_conn ret=0`、`bluetooth le_host_supported ok`、
  `bluetooth le_local_addr_persisted FC:AB:9A:D9:22:B3`（随后 `le_local_p256_failed` 记录为
  LE 密钥生成子项失败）、ps 中 `usbhostd [4t]`、`btd`、`hid_keybd/hid_moused` 均正常运行；
  真机蓝牙协议栈已从 USB 固件装载打通到 HCI 层。
  随后通过 `btctl`（`dev_cmd("/dev/bt0", ...)`）验证扫描：`state` 返回
  `powered=1 ready=1 scanning=0 slice=0 devices=0 le_supported=1`；`scan 8` 返回
  `scan_begin seconds=8`；等待后 `devices` 列出 5 个真实广播设备（4 个 LE：`RR_1230`、
  `midea`×2、`RR_0104`，1 个经典 BR/EDR：`Panasonic Viera class=0x00043C`，RSSI -92~-95），
  `devices_done count=5`，`state` 回读 `scanning=0 devices=5 le_only=4`；
  HCI 扫描与发现结果缓存真机通过。`le_local_p256_failed` 进一步取证：细粒度日志显示
  HCI `LE Read Local P-256 Public Key` 命令状态 status=0，但轮询窗口内未收到对应
  LE Meta subevent（`got=0 valid=0`；把等待延长到 5s 仍无事件）；2026-12-18 第二轮在
  `bt_poll_until` 窗口内打开逐事件日志，2s 内连任何 HCI 事件包都未到达，且无未知
  LE Meta subevent，确认不是解析/过滤问题，而是该 MT7925 固件在仅完成当前 WMT
  PATCH_DWNLD/FUNC_CTRL 流程后不产生该完成事件（可能还缺厂商初始化或该固件不实现
  此异步命令）。当前不阻塞 LE 扫描；SMP 保持 `sc_local=false` 走 legacy 配对路径，
  后续如要支持 SC-only 设备需补控制器特性/厂商命令或改用主机侧 P-256。
  2026-12-18 已补主机侧回退：新增 `system/gui/drivers/btd/btd_p256.c`（仿射→Jacobian
  P-256 标量乘、模 p 乘约简、Fermat 求逆与曲线/标量校验），`btd_le.c` 在控制器
  `LE Read Local P-256` 无完成事件时用 `bt_fill_random` 生成本地私钥并计算公钥
  （`le_local_p256_software`），`bt_le_generate_dhkey` 在软件密钥模式下直接做主机侧 ECDH。
  宿主标准向量对拍通过：标量 1/RFC 向量公钥、两组私钥双向 ECDH 共享秘密均逐字节一致；
  真机启动 boot.log 记录 `bluetooth le_local_p256_software`，随后 6s 扫描仍发现 5 个设备
  （`devices=5 le_only=4`）。尚未有真实 SC 外设完成配对，因此硬件配对/连接仍需后续验收。
  2026-12-18 进一步确认 `bsp_usb_bt_poll()` 的 WMT 下载/初始化已是非阻塞状态机，移除 rootfs
  `/etc/init.rd` 中对 `btd` 的旧禁用并改为自动启动（测试脚本不再手动拉起）：真机 ps 显示
  `usbhostd [4t]`、`hid_keybd`、`hid_moused`、`btd` PID174 共存；`btctl state` 为
  `powered=1 ready=1`，6s 扫描发现 4 个设备（含经典设备），`btinfo` 为
  `claimed=1 ready=1 stage=12 chip=7925 fw=4200`，boot.log 中
  `btmtk: firmware and protocol enabled`、`le_host_supported ok`、`le_local_p256_software`
  正常，确认 BT 异步自动接通不再阻塞 HID 输入。随后同时在 init.rd 启用 BT HID 输入
  服务（`hid_moused /dev/mouse1 /dev/bt0 bt`、`hid_keybd /dev/keyb1 /dev/bt0 bt`）；
  真机 ps 同时存在 USB 与 BT 两套 hid_keybd/hid_moused（PID166/170 与 177/179）及 btd
  PID174，USB HID 与蓝牙栈均保持阻塞等待/就绪状态，未互相干扰；真实蓝牙 HID 配对设备
  仍需后续有外设时验收。
- 新 USB ELF 已逐字节核对注入独立测试镜像；32 核 UEFI 下真实 QEMU xHCI 键盘/鼠标输入、
  键盘拔出后鼠标继续工作及键盘重插通过，NVMe 读写与 144 次成功 FLUSH、宿主读回一致。
  无限 `cat` 的 Ctrl-C 退出曾出现 ttyd/IPC 超时，尚未修复；有限长度读取完成，不将该问题隐藏为全功能通过。
- P0 UEFI 控制台已修：不存在 COM1 时不配置/写端口，发送等待有上限；ConOut 接收原始字符串及完整数值，
  ConOut 错误先停用再报告，避免递归；O0/O2 宿主与完整 UEFI 编译通过，真机仍待验收。
  已移除 BIOS/UEFI 内核汇编入口的 D–M/U 串口诊断及无界轮询，也移除早期进度函数把 UART 端口当内存的错误访问；
  保留 CPU 模式切换和 GOP 白条，真实汇编/对象编译、GOP 16/24/32-bit 宿主回归及原 profile/UART 测试通过。
  完整重建的新 Kernel/UEFI 制品也通过 32 核 UEFI、USB 键鼠/热插拔及 NVMe 回归，157 次 FLUSH 成功且宿主读回一致；
  QEMU 保留验证用 UART，无 COM1 行为由宿主覆盖，仍不代表真机冷启/输入验收。
  GOP handoff 后仍停止内核屏幕写入，早期内核记录不能由 `/dev/log` 替代。
- P0 当前启动 RAM 日志已实现：`kernel/lib/src/kprintf.c` 在输出锁内、UART/GOP sink 前保存 64KiB 字节环，
  `kout_log_read` 只读尾部快照、不消费；printf 改用每次调用的栈上格式缓冲，消除跨核/嵌套格式化串扰。
  `X86_PLATFORM_KMSG_READ` 复用既有 `SYS_PLATFORM_CTL` root gate，长度限 64KiB，先准备用户写页再获取输出锁；
  `system/drivers/kmsg` 构建到 basic，但不自动启动、不自动写盘，默认将只读快照输出给调用者。
  O0/O2 的 SMP/non-SMP ASan/UBSan、32 并发写线程/512 一致快照、旧串扰复现、权限/边界/CLI I/O 回归通过，
  x86_64/aarch64 真实头编译及完整 Kernel/kmsg ELF 链接通过；这不是其他平台的硬件验收。
  最新 32 核 UEFI 制品已验证早期日志、GOP 交接后的 SMP/xHCI 记录、重复非破坏读取、USB 键鼠/热插拔及 NVMe，
  181 次 FLUSH 均成功，宿主独立读回 4943B 日志和测试数据，日志权限为 0600。
  环有限且 BSS 在新启动清零；不保证内核冻结/重启后仍可读，真机冷启、故障恢复入口与获授权持久介质验收仍待完成。
- P2 ACPI/只读 ECAM 基础已接入：RSDP/SDT 验证签名、完整长度与校验和，64 位 XSDT 优先且支持合法 RSDT；
  MCFG 校验段/总线区间、1MiB 对齐、地址溢出及重叠，ECAM 地址按 bus-zero-relative 计算，不减 start_bus。
  bootinfo v4 只在原 104B 前缀后追加 MCFG 字段；56KiB 交接块内内存图/MADT/MCFG 缓冲不重叠，
  MADT 与 MCFG 数据早期复制到内核，后续不依赖可回收 LoaderData 指针。
  修正 AllocateAddress 枚举为 2、GetMemoryMap 失败释放交接块；EBS 两次尝试均检查状态，使用最终内存图和 key，
  失败不跳内核，首次尝试后不再调用 ConOut。原 PCI 写入及中断/DMA 设置未改。
  root-only ECAM 信息接口与 pciinfo 工具已真实链接；无参数只查询，显式 BDF 才映射一个 4KB 页读取并撤销，默认不启动。
  O0/O2 的纯解析各 124 项、UEFI 交接各 908 项、内核复制各 122 项、PCIe CLI 各 149 项通过；
  高于 4GB 的 ACPI/ECAM 地址由宿主覆盖，尚无本轮真机高地址数据。
  新制品 32 核 UEFI 已验证 MCFG `0xe0000000`、NVMe ECAM 页 `0xe0010000` 与 CF8 五项一致、
  ARI/SR-IOV 扩展能力读取（未启用 VF），同时 USB/RAM 日志/NVMe 通过，170 次 FLUSH 成功；
  32 核 BIOS 仍安全拒绝未交接的 MCFG，其 USB/RAM 日志/NVMe 基线及 86 次 FLUSH 通过，宿主日志/数据读回一致。
  BIOS MCFG 交接、真机 ECAM、IVRS/VFCT、MSI-X 和 IOMMU 隔离仍待完成，不将只读配置查询等同于 PCIe/DMA 完整支持。
- P2 IVRS/VFCT 只读基础已实现：bootinfo v5 保留原 120B 前缀，追加两表描述；184KiB 交接块内各自最多 64KiB，
  内核再次验证完整 ACPI 帧并复制到自身缓冲，root query/fetch 接口限制表名/容量、准备用户页且拒绝请求与载荷别名，
  不消费原表、不做 MMIO 读写；旧 v4 的 MCFG 高端缓冲范围仍可用。
  IVRS 解析 IVHD10/11/40、IVMD、select/range/alias/special 及 ACPI HID/raw UID；未知内容保留边界且明确不支持，
  不构造 DTE/IRTE。VFCT 验证全部 VBIOS/LIB1 边界，精确匹配不自动 bus fallback，ATOM/MOTA 仅验证结构/签名。
  acpiinfo 仅接受显式表名，默认只输出；用户给出新文件时 O_EXCL/0600 导出，失败不把解析或硬件状态报告为成功。
  O0/O2 的纯解析各 16931 条断言、CLI 各 87 项、UEFI 交接各 1532 项、内核复制各 312 项、root 导出各 1386 项通过，
  真实头编译及完整 Kernel/UEFI/acpiinfo ELF 链接通过，未做本轮真机操作。
  32 核 QEMU 生成 IVRS 200B，两种 IVHD、IOAPIC 特殊条目、query/fetch 与 O_EXCL 导出均通过，VFCT 缺失正确拒绝，
  198 次 FLUSH 成功；另一轮明确注入合成 VFCT 616B，ATOM/导出与宿主逐字节对照通过，194 次 FLUSH 成功。
  两轮 ECAM、USB/热插拔、RAM 日志和 NVMe 基线通过，原始表权限 0600；合成 VFCT 不是本机 17540B VBIOS，
  生成 IVRS 也不是本机 502B 数据。真机表实体、UEFI 交接时 IOMMU/IR 实际 enable 状态、DMA 隔离和 GPU/NPU 执行仍待完成。
- P2 IOMMU 只读接管检查已实现：在 sys_info_init_arch、内核自行初始化 NVMe 前捕获，先按 IVRS 选择较新 IVHD，
  核对 AMD PCI identity/class/capability/base，临时 UC 1GiB 窗口只在启动单核作用域使用，恢复原 PDPT 项并刷新 TLB；
  物理宽度来自 CPUID，越界/冲突不访问设备。只保存寄存器，不写控制位、不禁用/接管 IOMMU。
  IVRS EFR 镜像与 MMIO EFR 分开保存，避免 live 采样把早期 MMIO 值冒充表镜像；root snapshot/RAM 资格接口
  保护复制和物理页查询，读取资格保留 Runtime/ACPI RAM，但不改变可分配 RAM/free-list。
  iommuinfo 默认只显示不可变早期快照，显式单位才作 live PCI/MMIO 检查；显式 requester 才在完整 RAM 页上读取 DTE，
  复制前后复采样，未知/改变不推断稳定，IRQ 字段只报告 configured，不将 GA/XT/IA 能力等同于有效 IR。
  O0/O2 采样/DTE 各 401346 条断言、kernel adapter 各 153110 检查、CLI 各 195 项及全部65536个 DTE位置通过，
  真头编译与完整 Kernel/iommuinfo ELF 链接通过，旧 v5/bootstrap/PCI/日志回归保持。
  32 核 QEMU 实际早期和 live CONTROL=0、EFR=0x29d3、DeviceTable=0，无控制/表地址变化；空 DTE 正确拒绝，
  ECAM/IVRS、USB/热插拔、RAM 日志/NVMe 回归通过，208 次 FLUSH 成功，0600状态日志与数据宿主读回一致。
  QEMU 不证明物理 Strix Halo 的接管状态，也未覆盖有效硬件 DTE 的 DMA/IRQ行为；固件资源保留、安全接管、
  per-device DMA isolation、MSI-X 与 GPU/NPU 执行仍待完成，当前不自动开启/关闭 IOMMU 或中断重映射。
- 后续每批只在对应硬件门槛通过后更新状态；没有证据时保持“基础/缺失/待验收”。
- 真机验收前确认 EwokOS 当前 DHCP 地址和服务；Linux 构建机别名不能代替板端地址，
  其无 SSH banner 不能证明板端停机。冷启动与屏幕/持久日志链也需先确认。
- 安装启动文件、设备复位、固件加载、故障注入、写盘及电源动作逐项确认；
  不自动格式化，不写已挂载的 Linux NVMe，不把会挂死的试验放进默认启动脚本。
