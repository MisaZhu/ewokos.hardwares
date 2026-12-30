# MacBook Pro 14 英寸 M4 驱动与子系统进度

当前板级移植已在目标机完成 m1n1 启动链、rootfs 与 ESP 部署，并验证可启动进入 EwokOS。内建面板已通过接管 iBoot 运行态 DCP 会话点亮（3024×1964@120Hz，74 行刘海偏移），DCP 不可用时仍回退固件 framebuffer；外接 USB-C DP/HDMI 拓扑路径（含 AOP GPIO41 HDMI HPD 检测与 J604 ATC CIO 校准表）已接入。内建键盘/触控板经 DockChannel MTP 驱动 `mtphid` 接入 HID 输入栈并已实机验证。音频六功放（含 AP GPIO15 SDZ 使能与按 J604 提供者顺序的每功放 TDM slot 选择）、双 SPMI USB-PD、三路 USB-C 主机控制器、SMC 电池/AC 状态、键盘背光 PWM 与 GL9755 SD 读卡器驱动（含 UHS SDR104 调谐/周期重调谐与 dart-apcie2 SDMA）已按 J604 拓扑调整；合盖/开盖显示睡眠唤醒、AC 插拔检测、`devcmd /dev/power0 shutdown` 与电源键长按 3 秒快速关机已上机验证；硬件级系统深睡/唤醒、充电控制与面板背光等仍待补。代码位于 `hardwares/apple/m4/skus/macbookpro/` 以及共享的 `system/`、`system/gui/` 目录。

| 子系统 | 当前状态 | 说明 / 待完成 |
|---|---|---|
| 内核 / SMP / AICv3 / timer / UART / WD1 | 可编译，已随 EwokOS 启动 | T8132 同 SoC；按 J604AP 设备树复核内存/MMIO/carveout |
| EFI / 引导 | 已部署并验证启动 | APFS 启动 stub + ESP + m1n1/U-Boot EFI 链；`BOOTAA64.EFI`/`KERNEL.BIN`/`INITRAMFS.IMG` 已部署；启动盘图标与 m1n1 logo 已替换 |
| 显示（固件回退） | 已验证（回退路径） | DCP 未就绪时回退 UEFI/iBoot framebuffer；已支持 28 MiB 映射、GOP `format/red_mask/green_mask/blue_mask` 像素转换、CPU 启动图与越界保护 |
| 显示（内建面板 DCP） | 已上机验证 | `displayd` 对 J604 增加内建面板路径：检测到 DCP 电源域 active 且 ASC `CPU_CONTROL` RUN 时直接接管 iBoot 留下的运行态会话（跳过 power-cycle、PMGR reset 与固件重映射，仅做暖机 RTKit INIT/HELLO），通过 iboot `disp0-service` 获取面板时序并设置 mode/surface；实机选中 3024×1964@120Hz。保留冷启动回退路径：`dcp@30ae00000` 无 DPTX 配置、DISP0 电源域使能/复位；内建面板不要求 HPD 置位（仅有有效 timing/color mode 即可继续，并跳过外接热插拔轮询）；PMGR 扩展到 0x26000 并在 `disp_cpu`/`dispext0_cpu`/`dispext1_cpu` 断电/上电时分别应用 J604 `apple,retention-workaround`（`0x2504c`/`0x25070`、`0x256cc`/`0x256f0`、`0x25b4c`/`0x25b70`）；DCP 活动域 power-cycle 前还会读取 `clock-protection-slice-index`（fallback 42/8/5/4/30/29）并清除 PS_PROT（`0x38079c000`）对应切片 bit4，恢复供电后再写回保存值；内建面板按固件 framebuffer 高度与 DCP 模式高度差推导刘海行数（J604 为 74 行），DCP surface 保持全高 3024×1964，GUI 可见区通过 `_fb_info.yoffset` 偏移到刘海下方并发布 3024×1890 几何；T8132 PMC 显示接口投票位（`0x3828aa000`：`BWR_ENABLE 0x2020`、`BOOST_ENABLE 0x2028`）按 J604 配置维护，内建 disp0 在 DCP 上电后若发现 iBoot 只置 boost bit0 未置 BWR bit0 则补开 BWR bit0，活动域 power-cycle 时保存/清除/恢复 boost+bwr bit0，外接 dcpext0/1 在域上电时设置/断电时清除各自 BWR/boost 位（dcpext0 bwr bit3 + boost bit1，dcpext1 bwr bit4 + boost bit2）；合盖时 powerd 向 `/dev/x`、`/dev/disp0` 等节点扇出 `sleep`，内建面板路径不得向运行态 DCP 调用 `IBOOT_SET_POWER(false)`（J604 实测该调用会导致 `rtkit(dcp): IOP crashed!`，黑屏后无法唤醒）；`displayd` 仅置 `sleeping` 并保留 DCP 会话，靠 xserverd 黑帧与键盘背光/触控板等外设休眠扇出实现睡眠，开盖 `wake` 清状态并由 xserverd 全量重绘，实机已确认合盖灭屏、开盖恢复。`devcmd /dev/disp0 status` 可查询面板电源/休眠/亮度/当前模式/DP 音频状态；`devcmd /dev/disp0 brightness [8..255]` 已实现软件调光回退（gamma 2.2 预补偿 LUT 线性化亮度）并将值持久化到 `/tmp/displayd.brightness`，displayd 重启后自动恢复（调光时通过 `fbdisplayd_set_g2d_scanout(0)` 切到 CPU flush 对 RGB 做线性缩放，恢复 255 时重新启用 g2d scan-out），QuickPanel 亮度滑块可用；硬件 DCP 背光/亮度控制仍待补。失败时回退固件 framebuffer |
| 显示（HDMI / USB-C DP） | 部分移植，待上机验证 | J604 外接：dcpext0/1 经各 ATC crossbar（selector 2/4）到 ATC0/1/3；`adt_stub`/`pmgr_stub`/`atc_phy`/`dptx_phy` 已补 ATC0/ATC2 基址与 PMGR 域，`atc_phy` 对 ATC0/1/3 应用 J604 DTS 的 `tunable-cio-*` 校准表；HDMI 经 dcpext0 + ATC2，已通过 AOP GPIO41 读取 HPD 并在无热插拔时跳过 10 秒等待；pcon0（i2c0 0x08）由 DCP 固件保留控制（Linux 仅有 binding 文档，无主机驱动）；外接显示 sleep/wake（以及 `DISPLAY_CMD_PANEL_POWER`）也通过 `dcp_ib_set_power` 与 `displayd_program_mode` 关/开显示并同步休眠状态，休眠期间暂停热插拔重连以免重新点亮，唤醒即使模式恢复失败也会解除休眠状态并重置主/PD HPD 状态以重新触发模式配置，唤醒重配显示且当前无 DP 音频流时会使旧音频 cookie 失效；外接 DP 音频经 DCP AV audio endpoint 0x29，`GetElements` 使用 OSSerialize 解析器解析 `ElementData` cookie（32/24 字节）并按 48 kHz/16-bit/2ch 选择，随后执行 Open/Prepare/Start link（未知的 DidStart(8) 降为非致命日志）；音频端点已注册但尚未选到 cookie 时，每次 `DP_AUDIO_CMD_OPEN` 会重新执行元素探测；EPIC 服务回调会捕获 Group 2/Command 1 的 Terminate 报告并清除已选 cookie；外接屏重连或 hotplug 模式切换且当前无 DP 音频流时会调用 `dcp_audio_reset_cookie()` 强制下次 OPEN 重新解析元素 |
| NVMe / 存储（ANS2） | 已用于启动 rootfs | DART/SART 流与分区探测按目标机验证；ext3 rootfs 挂载到 `/` |
| SD 卡读卡器（GL9755 PCIe） | SDMA/PIO SDHCI，待上机验证 | 新增 `bsp_sdhci.c`：经 ECAM `0x1cb0000000` 查找 `17a0:9755`、SMC `gP19` 写 `0x01000001` 使能读卡器供电、映射 BAR0，先经 `dart-apcie2` SID1 将 64 KiB bounce buffer 映射到 DART 并以 SDMA 按 4 KiB（8 扇区）分块读写，SDMA 能力/映射/传输失败时自动回退 SDHCI PIO 单扇区读写；修正 SDHCI 3.0 时钟分频计算，支持 CMD6 切换到 high-speed 50 MHz、ACMD6 4-bit 总线宽度，并通过 CMD11 切换 1.8V 后优先尝试 UHS-I SDR104（CMD6 切模式 + 200 MHz + SDHCI CMD19 执行调谐），调谐成功后使用 SDR104；切换或调谐失败会自动断电重初始化并回退 SDR50（100 MHz），再次失败才回退 SDR12/3.3V/25 MHz；`bsp_sd_init` 接入通用 `sd_init_ex`。读取 `PRESENT_STATE` 的 card_detect 与 bit19 write-protect，WP 置位时拒绝写入；SDR104 在每次传输前按 1 秒或主机 retune 事件执行周期重调谐，连续失败 3 次后关闭周期重调谐；读卡器初始化对卡检测（连续 10 ms 有效）和写保护（10 次采样多数）做 debounce，无卡时快速失败；SMC gP19 上电等待 100 ms、下电等待 10 ms，PCIe 枚举最多重试 20 次并检查 `bsp_pci_enable`，SDHCI 上电等待 5 ms，初始化失败会做 20 ms 总线断电复位并重试一次；完整时序仍待上机核对 |
| GPU / AGX | 继承基线，可编译 | Apple9 计算/2D/3D 路径同 T8132；已同步 Mac mini 基线优化：`AGX_SHADER_COPY_VEC` 4x4 uvec4 对齐 blit 与 G2D 4 行打包、AGX 分派 stamp tick 等待与 UAT 整页批量映射/解映射、G3D 大三角形 48 路细分与按需 cache clean、NVMe 4 槽 bounce 流水线（最多 16 条并发 IO）；GPU 窗口/carveout 与 UAT 地址按 J604AP 复核 |
| GPU kllm / 推理栈 | 可编译，未上机验证 | 通过板级能力开关构建 `kllm`/`llm`/`llm_server`；设备码取自本板 `agxcompiler`/`kuda`；已同步基线 kllm shader 的 Q4 反量化与 warp 归约优化 |
| 视频解码（AVD） | 继承基线，未上机验证 | AVD 固件由 `AsahiLinux/avd-fw` 构建 |
| 音频 | 已按 J604 拓扑调整，待上机验证 | `bsp_tas2764.c` 支持 i2c3 0x38..0x3d 六功放，初始化时拉高 AP GPIO15（展平索引 122）共享 SDZ 使能线并从硬件关断唤醒，按 J604 ADT 提供者顺序为每个功放配置 TDM 播放 slot（0x38..0x3d 对应 0/2/4/1/3/5）、启用 ADT 指定的 VSNS/ISNS sense TX slot，并按 `amp-tx-zd-config` 行 0/1（LW1/RW1）设置 SDOUT_HIZ 空闲槽零驱动与 FORCE_0_EN；`bsp_cs42l84.c` 使用 i2c1/0x4b、nub GPIO17 reset 与 ring-sense 插拔检测（读失败重试 3 次并返回 -1，避免瞬态 I2C 错误被误判为拔出），并对带麦克风耳麦实现 Linux `REMOTE_BUTTON_STATUS1`/`HS_DET_STATUS2` 线控轮询（30 ms 周期、250 ms 去抖并丢弃拔出假短接按键），m4soundd 将音量加减键写入 `/tmp/m4soundd.volume` 并即时重设 codec 音量；m4soundd 启动时读取 J604 `speaker-id-gpios`（AP GPIO4/13）并记录 `speaker-id`，提供 `devcmd /dev/sound0 status` 查询路由/休眠/DP/周期/音量信息；六槽按 J604 LW1/RW1/LW2/RW2/LT/RT 输出立体声，并支持 `sleep`/`wake`（display sleep 时静音/关功放，DP 路由下停止 DP 音频流并暂停 feeder，wake 时重配 codec/功放并恢复音量，DP 路由下重新执行 `DPA_CMD_OPEN` 并按新 period 复位 ring/重采样状态；若唤醒打开暂时失败则暂停 DP feeder 并每 2 秒重试）；各功放 ADT 校准/speaker-config 与实机音频仍需核对 |
| Wi-Fi / 蓝牙（BCM4388C2 `guam`） | 驱动继承，固件名已切 `guam` | `m4_wifi.c`/`m4_wlan_fw.c` 使用 `guam` 固件；`bsp_bt.c` 支持 `guam-a`/`guam-u` 回退；`bsp_bt.c` 发送 BTBF 前优先经平台数据中的 DTB 地址解析 `bluetooth-taurus-calibration-bf`/`brcm,taurus-bf-cal-blob` 属性（要求 `BLOB` 头），缺失或无效时回退 `/etc/firmware/brcm/brcmbt4388c2-btbf-cal.bin` |
| 有线以太网 | **N/A** | MacBook Pro 无内置以太网；`bsp_eth.c` 不适用 |
| 内建键盘 | 已上机验证 | `mtphid` 接管 iBoot 预加载的运行态 MTP（不冷启动 ASC、不发送冷启动 INIT/HELLO），先启用 STM 并在 STM ready 后启用 keyboard 接口（使能命令 ACK 超时会自动重发，最多 5 次），解析 INIT 消息中的键盘 HID 描述符以提取标准键盘 Report ID、Apple Fn/Globe 位、Consumer Control（Usage Page 0x0C）与 Apple Top-Case Vendor（0xFF01/0x00FF）报告布局，向 `/dev/keyb2`（`hid_keybd`）转发 8 字节键盘快照；已实现 Apple `fnmode`（0/1/2，默认 1 媒体优先，持久化 `/tmp/mtphid.fnmode`，`devcmd /dev/mtphid0 fnmode` 切换）、顶部 F1..F12 专用媒体/功能键异步分发（F1/F2 屏幕亮度步进、F3 启动器、F4 窗口切换、F5/F6 键盘背光步进、F7..F9 媒体控制、F10 静音切换、F11/F12 音量步进，支持长按连发且不向终端泄露原始键码）、Fn 导航键（Backspace→Delete、方向键→Home/End/PgUp/PgDn、Return→KP_Enter）以及共享 Report ID 1 的键盘/Consumer 列表分流修复；`keyb` 长按连发阈值调整为 500ms，避免正常按压产生重复字符；`kbdlightd` 提供 fpwm1 键盘背光 `/dev/kbdlight0 brightness [0-255|up|down [step]]|status|sleep|wake`（默认 128，保存到 `/tmp/kbdlightd.brightness`，display sleep 关灯、wake 恢复） |
| 内建触控板 | 已上机验证 | `mtphid` 在 STM ready 门控后启用 multi-touch 与 actuator，经 `dart-mtp` 上传 `tpmtfw-j604.bin`，按 power method 2 驱动 SMC `gP1c` AFE reset（gpio-macsmc `CMD_OUTPUT` 编码 assert `0x01000000` / release `0x01000001`），解析 38 字节头（含左/右/中物理按键位）/30 字节触点报告（含按 Linux magicmouse-mtp 规则的状态化手掌过滤：按 path ID 维护 palm/candidate/landed，连续帧候选与落地宽接触确认）并查询 `0xd9` 尺寸以计算 raw/mm 工具分辨率（12 mm tool 阈值；查询失败时保留 fallback 并每 3 秒重试），向 `/dev/touchpad0`（`hid_touchpadd`/`xtouch -m`）发布 PTP 帧，已支持两指垂直/水平滚动、两指轻点右键、两指捏合缩放（`Ctrl`+`+`/`-`，`pinch_enable` 可配）、三指轻点中键、三指滚动、四指轻点/上滑切换启动器、四指左右/下滑切换焦点窗口（独立 `GS_FOUR`/`GS_FOUR_REST` 状态机与 4 触点 ID 追踪防错峰抬指误触，`four_finger_enable` 可配）、单指点击/拖动与 `scroll_invert`/`tap_drag` 配置；`xtouch` 加入约 2mm 实体按压 click slop 与同接触周期锁存，消除“一次按压补发第二次点击”和按压抖动导致的丢单击，并移除会吞掉快速连续点击的双击折叠；actuator ready 后按 Linux `hid-apple-mtp-haptic` 语义发送 feature report `0x21` 切回 device-controlled 模式，提供 `devcmd /dev/mtphid0 haptic [...]` 持久化点击强度与波形播放 |
| USB Host（DWC3 / xHCI） | 已按 J604 三路 USB-C 调整，待上机验证 | 仅 ATC0（Left Front）/ATC1（Left Rear）/ATC3（Right）三个 DWC3/xHCI；不再启用 J773g 的 ATC2 前置 hub，PD 端口索引与 xHCI 一一对应；`dwc3.c` 的 ATC CIO 校准已改为 J604 `tunable-cio-*` 每 PHY 表（common/lane/eq/post），USB2/3 通用 tunables 沿用 T8132 基线 |
| USB-C / PD / ACIO | 部分移植，待上机验证 | `bsp_spmi` 支持 a0/a1 两条 SPMI 总线；`bsp_usbpd` 映射 hpm0(0x0c,a0 Left Front)、hpm1(0x0a,a0 Left Rear)、hpm3(0x0c,a1 Right)；ACIO0/1/3 与三个端口对应，J604 DTS 注明三个 USB4 路由器的 RC/NHI/PCIe/NHI tunables 与 DROM 与 J713/J773g 相同，`atc_phy` USB4 路径改用 J604 的 CIO 每 PHY 校准表；MagSafe 3 的 hpm5（nub-spmi-a0 USID 0x08，仅 Power In）已加入 `bsp_usbpd_magsafe_boot/probe`，powerd 启动后引导至 S0、轮询状态并在 controller 仍为 source role 时尝试切到 sink，提供 `devcmd /dev/power0 magsafe`；实际充电合约/电压切换待上机验证 |
| 电源 / 电池 / 传感器 | 已上机验证（电量/AC/合盖/关机/快关机），深睡与充电控制待补 | `powerd` 增加 SMC `B0AV`/`BUIC`/`CHIS`/`CHSC`/`BSFC`/`CHCE`/`CHCC` 电池与 AC 状态读取，`/dev/power0` 返回 `{present, charging/ac, percent}`（byte1 在外接电源在位或实际充电时为 1，状态栏图标随 MagSafe 插拔变化；实机 100% 满电 AC：`bsfc=1 chsc=0 chce=1 chcc=1 ac=1 charging=0`；拔插 MagSafe 观测到 `ac=1→0→1`，电量百分比由 `BUIC` 读取），`devcmd /dev/power0 battery` 输出电压/电流/容量/循环/温度（按 `B0AT - 2732` 修正十进制温度）/时间、`BITV` 最低电压、`BCF0` 临界标志、`CHWA`/`CHLS` 充电限值及 `AC-n`/`AC-i`/`ACPW` AC 参数（J604 无 `CHTE`/`CHWA`，满电 `CHNC=0x00400001`），`charge [auto|inhibit|discharge|limit N|status]` 通过 SMC `CH0C`/`CH0I`/`CH0J`/`CHLS`/`CHWA`/`CHIE` 控制充电策略并持久化到 `/tmp/powerd.charge`（重启自动恢复；无 `CHLS`/`CHWA` 时以 `CHTE`/`CH0C` 执行 `[N-5%, N]` 软件滞回限充，J604 实际控制行为待验证），`fan [status|auto|smc|min|max|manual <rpm>]` 针对 J604 SMC 默认不主动拉升风扇的特性实现主机侧滞回温控闭环（每 3 秒采样 `Te*`/`Tp*` 峰值温度，55°C 起转、50°C 交回 SMC 静音、65..85°C 线性拉升至 `F0Mx`，支持 `F0Md`/`F0md` 与 `Ftst` 解锁回退，并在关机/重启前自动交回 SMC），`magsafe` 显示 hpm5 PD 状态（实机 MagSafe 3 合约 `fixed 20000 mV 3390 mA`）并在需要时切换 sink，`sensors`/`rails` 读取温湿度/风扇/功率及 93 路电源轨，`lid`/`wakereason` 读取合盖（`MSLD`）与 `MBSW`/`MBSE` 唤醒原因（实机开盖 `lid=0`，关机后按键开机 `MBSW bit0 pwrbtn`）；SMC 通知回调处理合盖/电源键/充电源事件，250ms 轮询 `MSLD`/`bHLD` 并与 `0x7203`/`0x7201` 事件合并，实现合盖/开盖与电源键短按 display sleep/wake 扇出、电源键长按 3 秒快速关机；`devcmd /dev/power0 shutdown` 经 `MBSE=offw/off1` + SPMI PMU `boot_stage=0`/`shutdown_flag bit3` 已实机验证可干净断电，上电后正常回到 EwokOS；硬件级系统深睡/唤醒仍待补 |
| 输入 / 桌面 | 继承共享组件 | X/misa/xlauncher/statusbar 等共享组件可编译；依赖显示与输入驱动就绪 |
| ANE / 神经引擎 | 未启用 | 不在当前基线范围 |

## 内建键盘与触控板（DockChannel MTP）

J604 的内建输入不经过 SPI HID，而是 `dockchannel-mtp` → `AppleHIDTransportDeviceFIFO` → `AppleHIDTransportProtocolSCMFIFO`。设备树 `iop-mtp-nub` 标记 `pre-loaded`/`no-firmware-service`，MTP 固件由 iBoot 预加载，无需从 rootfs 重新下载 `J604_MtpFirmware.im4p` 或 `J604_InputDevice.im4p`。但 multi-touch 触控板必须由主机上传 `J604_Multitouch.im4p` 转换出的 `apple/tpmtfw-j604.bin`（见 [firmware.md](firmware.md) 第 5 节），并通过 power method 2 与 SMC `gP1c`（`function-afe-reset`，gpio-macsmc `CMD_OUTPUT` 编码：assert `0x01000000` / release `0x01000001`）驱动 AFE reset；只启用 multi-touch 接口不会收到触摸报告。`mtphid` 接管已运行的 MTP ASC，不清空 DockChannel 初始通告 FIFO，也不发送冷启动 INIT/HELLO。

板级驱动 `system/drivers/mtphid/` 负责：

- 启动 `mtp@94600000` 的 ASC 并完成 management Hello/EPMap/AP power 握手；
- 轮询 `dockchannel-mtp@94B00000` FIFO（不使用中断），解析 MTP 帧、校验和与 `comm` 通知；
- 处理 `InitMsg` 中的 HID descriptor/GPIO 描述（`afe-reset`→SMC gP1c、`stm-reset`→SMC gP1d）/产品名称块，向 firmware 发送 `DeviceEnableMsg`；
- 处理 `GPIORequest`：对 `function-afe-reset` 通过 SMC `gP1c` 写 gpio-macsmc `CMD_OUTPUT` 电平脉冲（assert `0x01000000` 保持后 release `0x01000001`），并回 `GPIOAck`；
- 按 Linux dockchannel-hid 顺序启用 MTP 接口：先启用 `stm`，等待 STM ready 后再启用 keyboard/multi-touch/actuator/tp_accel；若固件未提供 STM，则 1 秒超时后回退放行；STM ready 后通过 GET_REPORT `0x10`/`0x11` 查询并记录设备 vendor/product/version/keyboard_type 与序列号内容（失败时每 3 秒重试）；
- 在 multi-touch 接口使能后加载 `/usr/lib/firmware/apple/tpmtfw-j604.bin`，用 `dart-mtp` 建立 DMA 映射并通过 comm 接口 `0x95` 上传固件；按 dockchannel-hid 的 inherited-MTP power method 2 流程，上传前先通过 SMC `gP1c` 保持 AFE reset 约 50 ms，上传后跳过 OFF 仅执行 ON 的 `0x40` will-change / AFE release / has-changed 序列；固件缺失或上传/PM2 失败时每 3 秒重试，便于启动后再放入固件文件或恢复瞬态失败；
- 触控板就绪后通过 multi-touch 接口 feature report `0xd9` 查询传感器尺寸与坐标范围，解析 38 字节头（offset 22 触点数、23 按键）加 N×30 字节 `tp_finger` 报告（路径/状态、`abs_x`/`abs_y`、`touch_major`/`minor`），归一化为 PTP 帧转发到 `report id 5`（`hid_touchpadd` `/dev/touchpad0`，由 `xtouch -m` 处理指针/点击/拖动/手势）；保留 Magic Trackpad 2 report id 0x02（12 字节头 + N×9 字节触点）与鼠标模式回退；
- 将 keyboard 接口报告转发到 libhid `report id 2`（`hid_keybd` `/dev/keyb2`）。
- 在 actuator 接口 ready 后发送 feature report `0x21` 将执行器切回 device-controlled 模式（固件在触控板按下/抬起时自行播放 Force Touch 点击波形），查询 `0x22`/`0x23` 波形并记录 boot 强度；`devcmd /dev/mtphid0 haptic [status|device|host|strength PRESS RELEASE|click press|release|deep [STRENGTH [SOFTNESS]]]` 可查看/调整点击强度，或经 output report `0x53` 播放 host-controlled 按下/深按/抬起波形。

启动项位于 `system/etc/xwin/init.rd`：`/drivers/macbookpro.m4/mtphid /dev/mtphid0`，`hid_keybd /dev/keyb2`、`hid_moused /dev/mouse2`、`hid_touchpadd /dev/touchpad0` 与 `/sbin/x/xtouch -m /dev/touchpad0`。可用 `devcmd /dev/mtphid0 status` 查看 ASC、触控板固件启动/ready/尺寸查询状态、工具分辨率、x/y 原始坐标范围、host state、手掌/候选位图与报告计数；STM ready 或超时放行后会在使能延迟接口前自动发送一次 Host State awake（0xc1/2，400 ms 超时，awake 失败重试 2 次；手动 wake 失败时主循环每 2 秒重发 awake 直到恢复），`hoststate [status|sleep|awake]` 与兼容 powerd fan-out 的 `sleep`/`wake` 别名也可手动发送供实机验证。

## J604 显示与外围拓扑移植说明

- **内建面板 DCP**：`displayd` 在检测到 `apple,j604`/`J604AP` 后优先启动 `/arm-io/dcp` 面板路径（无 DPTX PHY）：J604 的 iBoot 已把 DCP 固件以运行态交接，因此当 PMGR 显示域 active 且 ASC `CPU_CONTROL` RUN 时，直接接管该 live session——跳过 `DISP0_CPU0` power-cycle、PMGR reset 与固件 DART 重映射，仅做暖机 RTKit INIT/HELLO，经 iboot endpoint `0x23` 的 `disp0-service` 获取面板时序并设置 mode/surface。实机选中 3024×1964@120Hz，`displayd` 以全高 surface 输出并把 GUI 可见区设置在 y 偏移 74、高度 1890（与 3024×1890 固件 framebuffer 可见区一致）。冷启动回退路径仍保留：包含 `DISPLAY0_CPU0` 电源域使能/复位、PMGR retention workaround（`0x2504c`/`0x25070` 等）、PS_PROT clock-protection 清理、PMC disp0 boost/BWR 维护、RTKit 残留消息容错，以及失败时回退固件 framebuffer。合盖/开盖和电源键短按通过 `sleep`/`wake` devcmd 扇出：内建面板路径不调用 `IBOOT_SET_POWER(false)`（J604 实测会致保留的运行态 DCP 固件 `rtkit(dcp): IOP crashed!` 并在唤醒后黑屏），`displayd` 仅置/清 `sleeping`，由 `xserverd` 黑帧与键盘背光/触控板等外设休眠扇出完成显示睡眠，唤醒后全量重绘；硬件面板关电/深睡仍待补。`devcmd /dev/disp0 status` 查询面板电源/休眠/亮度/当前模式/DP 音频状态；`brightness [8..255|up|down]` 提供软件 gamma-2.2 调光并持久化到 `/tmp/displayd.brightness`（调光时经 `fbdisplayd_set_g2d_scanout(0)` 走 CPU flush，恢复 255 重新启用 g2d scan-out）；硬件 DCP 背光/亮度控制仍待补。
- **外接显示**：J604 的 `dcpext0`/`dcpext1` 通过各 ATC crossbar 输出（`apple,typec-mux-indices` 为 2/4），USB-C 端口为 ATC0 Left Front、ATC1 Left Rear、ATC3 Right；`adt_stub` 增加 `atc-phy0/2` 路径与兼容判断，`pmgr_stub` 补 ATC0/ATC2 电源域偏移，`atc_phy`/`dptx_phy` 支持四个 ATC 索引与基址。`atc_usb4_init_idx` 对 J604 按 PHY 应用 `t8132-j604-atcphy-tunables.dtsi` 的 `apple,tunable-cio-{common,lane0,lane0-eq,lane1,lane1-eq,post}` 表（ATC0/1/3 的 common/post 值不同）。HDMI 走 `dcpext0` + ATC2（`atc-phy2`、`atc2-dpxbar`、pcon0 i2c0 0x08、AOP GPIO41 HPD）；`displayd` 通过 AOP pinctrl（0x390824000）pin41 读取 HPD，线缆未插入时跳过 HDMI 尝试；pcon0 由 DCP 固件在启动时保留控制（Linux 仅提供 binding 文档，无主机驱动）。
- **音频**：J604 六个 TAS2764/SN012776 功放位于 i2c3 0x38..0x3d（LW1/LW2/LT/RW1/RW2/RT），共享 AP GPIO15 SDZ 使能线（高有效，展平索引 122）与 AOP 6 路 playback slot；`bsp_tas2764` 初始化先拉高 SDZ 再探测/复位功放，并按 J604 ADT 提供者顺序配置每功放 RX slot（地址 0x38..0x3d → slot 0/2/4/1/3/5，`TDM_CFG2.RX_SCFG=01b` + `TDM_CFG3` left/right 同 slot），同时按 `ti,imon-slot-no`/`ti,vmon-slot-no` 启用 `TDM_CFG5/6` 的 VSNS/ISNS TX sense slot（地址 0x38..0x3d 对应 I 0/8/16/4/12/20、V 2/10/18/6/14/22），并按 ADT `amp-tx-zd-config` 行 0/1（LW1 `0x00f0f0f0`、RW1 `0x000f0f0f`）写入 `SDOUT_HIZ_1..4` 及 `SDOUT_HIZ_9.FORCE_0_EN`，让左右低音单元在对侧功放的 sense 槽驱动零；初始化补齐 Linux Apple quirk（含 `0x147=0x02` 关闭 thermal threshold 1 与 `MISC_CFG2` immediate SDZ mode），停止时按 `apple,deferred-shutdown` 等待 150 ms 并执行 `0xfd:0x64` shutdown dance；`INT_LTCH0[1:0]` 过温/过流组故障触发 `bsp_tas2764_group_fail()`，拉低共享 SDZ 并使功放组保持失败关闭直到重载；`m4soundd` 6 通道输出按 LW1/RW1/LW2/RW2/LT/RT 左右交替；CS42L84 使用 i2c1 0x4b、nub GPIO17 reset 与 ring-sense 插拔状态，并轮询 `REMOTE_BUTTON_STATUS1`/`HS_DET_STATUS2` 检测耳麦音量加减与播放/暂停键（250 ms hold 过滤拔出短接）；m4soundd 将音量键同步到 `/tmp/m4soundd.volume` 并立即应用。各功放的 ADT `speaker-config` 增益与 `bop-config` 校准仍需上机核对。
- **I2C**：`bsp_i2c` 已扩展支持 J604 四条 AP I2C 总线（index 0=i2c1 0x3ad014000、1=i2c3 0x3ad01c000、2=i2c0 0x3ad010000、3=i2c4 0x3ad020000）及对应 AP GPIO pinmux（i2c0 104/103、i2c4 108/107）与 PMGR 电源域（0x288/0x290/0x2a0/0x2a8），为 HDMI pcon0 与面板侧 i2c4 器件后续初始化提供基础。
- **USB / USB-PD**：J604 仅有 ATC0/1/3 三路 DWC3/xHCI（ATC2 无 USB 控制器，固定用于 HDMI），`bsp_usb` 已移除 Mac mini 的 ATC2 前置 hub；`dwc3.c` 对 ATC0/1/3 的 USB3 host 路径同样应用 `atc_j604_cio_tunables.h` 中的 J604 CIO 每 PHY 校准（common/lane0/eq/lane1/eq/post）；PD 控制器跨 `nub-spmi-a0`（hpm0/hpm1）与 `nub-spmi-a1`（hpm3），`bsp_spmi` 已支持两条 SPMI 总线并用 usid bit7 区分总线，`bsp_usbpd` 端口顺序与 ACIO0/1/3 对齐。J604 DTS 注明三路 Thunderbolt 的 RC/NHI/PCIe 适配器/NHI tunables 与 DROM 与 J713、J773g 相同，因此沿用基线表；MagSafe 3 的 hpm5（a0 USID 0x08，仅 Power In，无液体检测）通过 `bsp_usbpd_magsafe_boot/probe` 引导至 S0 并纳入 powerd 轮询，插入且 controller 仍为 source role 时调用 `SWk` 切到 sink，可用 `devcmd /dev/power0 magsafe` 查看 PDO/RDO/角色；实际充电电压/电流与充电策略仍需上机验证。
- **键盘背光**：`system/drivers/kbdlightd/` 使用 `fpwm1`（0x3ad044000）channel 0 与 PMGR `pms_fpwm1`/`fpwm1` 域，按 J604 DTS `period=40000ns`、`min/max-duty-cycle-bp=542/3500` 计算 ON/OFF cycles（24 MHz 下 960 cycles 周期，对应 69..336 占空），提供 `/dev/kbdlight0`，init.rd 默认启动并设为 128；支持 `sleep`/`wake`（powerd display sleep 扇出），休眠时关闭 PWM 并保存当前亮度，唤醒时恢复。
- **未移植（依赖完整版本化固件/闭源协处理器协议，无法在当前 iboot/无 SEP 栈安全叠加）**：内建面板硬件背光/亮度（Mini-LED 背光由 DCP IOMFB endpoint `0x37` 接管，与当前 iBoot endpoint `0x23` 互斥，需整套固件 27.x 版本化 IOMFB RPC 客户端；当前 `/dev/disp0 brightness [8..255|up|down]` 软件 gamma-2.2 调光可用）、硬件级系统深睡/唤醒（Apple 私有 PMGR/S2R 休眠，无 PSCI）、内部 LEAP 麦克风实机验证（`/tmp/m4soundd.caproute=intmic` 已实现）、MagSafe 充电合约与 GL9755 SD 时序实机验证、相机/ISP（闭源 ISP 固件协议）与 Touch ID（Mesa R3 SPI + SEP 加密配对）。

## SD 卡使用

`bsp_sd_init` 通过 `bsp_sdhci` 探测 GL9755；卡插入后可用 `sdfsd /mnt/sd`（ext3）或 `usbfat32fsd /mnt/sd`（FAT32）挂载；读卡器初始化失败时会自动关闭 SMC `gP19` 供电。`sdhci` 日志会输出 `card_detect`、`card 4-bit UHS SDR104 1.8V`/`UHS SDR50 1.8V`（或 `UHS SDR12 1.8V`/`high-speed 50 MHz`/回退 `default 25 MHz`）与 `GL9755 ready, N sectors`。

## 验证入口

- 内核离线编译：`make -C hardwares/apple/m4/skus/macbookpro kernel`
- EFI loader 离线编译：`make -C hardwares/apple/m4/skus/macbookpro efi`
- 系统/桌面构建：`make -C hardwares/apple/m4/skus/macbookpro desktop -j1`（需先按 `docs/firmware.md` 准备固件）
- 内建输入驱动单独编译：`make -C hardwares/apple/m4/skus/macbookpro/drivers/mtphid -j1`（需先构建共享 `libewoksys`/`libhid`）

## 上机验证命令速查

```bash
# 显示/DP 音频/软件亮度
devcmd /dev/disp0 status
devcmd /dev/disp0 brightness
devcmd /dev/disp0 brightness 128
devcmd /dev/disp0 brightness up

# 电源/传感器/风扇温控/充电合约
devcmd /dev/power0 status
devcmd /dev/power0 battery
devcmd /dev/power0 magsafe
devcmd /dev/power0 rails
devcmd /dev/power0 fan status
devcmd /dev/power0 fan auto
devcmd /dev/power0 charge status
devcmd /dev/power0 charge limit 80
devcmd /dev/power0 lid
devcmd /dev/power0 wakereason
devcmd /dev/power0 shutdown      # root/sys; 断电后按电源键开机
# 已实机验证：合盖自动 sleep/灭屏、开盖 wake/恢复、MagSafe 拔插 ac=0/1、
# devcmd shutdown 断电、长按电源键 3 秒快速关机（bHLD 轮询）

# MTP 键盘/触控板/执行器
devcmd /dev/mtphid0 status
devcmd /dev/mtphid0 fnmode status
devcmd /dev/mtphid0 haptic status
devcmd /dev/mtphid0 haptic strength 160 128
devcmd /dev/mtphid0 hoststate status

# 音频与键盘背光
devcmd /dev/sound0 status
devcmd /dev/sound0 volume status
devcmd /dev/sound0 volume mute
echo intmic > /tmp/m4soundd.caproute   # optional HPAI internal mic route (experimental)
devcmd /dev/kbdlight0 status
devcmd /dev/kbdlight0 brightness 128
devcmd /dev/kbdlight0 brightness up
```
