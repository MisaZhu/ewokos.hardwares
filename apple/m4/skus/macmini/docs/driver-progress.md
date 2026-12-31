# Apple M4 Mac mini 驱动与子系统进度

以下为当前 Mac mini 基线在真机验证过的能力与仍待完成项。驱动与板级代码位于 `hardwares/apple/m4/` 以及共享的 `system/`、`system/gui/` 目录。

| 子系统 | 已验证能力 | 代码位置 | 待完成/备注 |
|---|---|---|---|
| 内核 / SMP | 10 核 SMP（4× P-core + 6× E-core），16K 页表，UEFI 内存图，AICv3 中断控制器，ARM generic timer FIQ，高址 DRAM 直接映射，WD1 看门狗复位 | `kernel/` | 深睡眠/休眠未纳入基线 |
| EFI / 引导 | UEFI 启动器默认直接加载 32 MiB 级内核与 16 MiB bootstrap rootfs，boot chain 的 WD1 守卫保持 armed 并由 powerd 持续喂狗；bootstrap 挂载 NVMe ext3 后 `switchroot` 持久根，桌面服务随根启动 | `efi/`、`system/etc/basic/init.ramfs.rd`、`system/etc/xwin/init.rd` | macOS 启动选择器保留，用于开机选择 macOS |
| NVMe / 存储 | ANS2 控制器初始化，DMA 零拷贝与 scatter-gather（PRP1/PRP2/PRP-list，4 KiB 页，跨 8 MiB 分块），ext3 读取与持久 rootfs 挂载，Flush/Shutdown，SMART/Health 只读查询 | `system/libs/bsp/bsp_nvme*`、`system/drivers/sdfsd`（共享） | ANS2 Identify 仅报告单电源状态（无 APST/额外睡眠状态）；吞吐/多队列深度优化未完成 |
| 显示（DCP / HDMI / DP） | DCP RTKit 启动，HDMI 与 Type-C DP 输出；Back-right Type-C DP 支持 4K@60 8bpc（4-lane HBR2 5400 Mb/s）与原生 5120x2160@60（HBR3 8100 Mb/s），按实际链路速率/lane 数与 EDID timing 选择模式；HiDPI 桌面（scale 2.0）、5120 宽状态栏与窗口合成；运行期 mode/surface 重编程与 hotplug 重选模 | `system/drivers/displayd/`、`system/libs/bsp/`、`system/etc/x/x.json` | 仅做单显示器基线验证；多显示器热插拔/DP MST 未验证；外部 DP 默认 8bpc
| GPU / AGX | Apple9 计算队列（SGX/ASC RTKit、UAT VM、固件事件环排空），2D fill/blit/blend/scale 与 ARGB→w30r 扫描转换，portableGL 3D 管线（color/lit/tex/texcol/inst、clear2、深度锁、缓存 staging），全屏 compute 应用 | `system/libs/agx/`、`system/libs/bsp/bsp_g2d.c`、`system/libs/bsp/bsp_g3d.c`、`system/libs/m4pglc/` | 软件兼容性边界：部分 portableGL 组合仍走 CPU 解释器；更复杂 mesh/多 lane 光栅优化可继续推进 |
| GPU kllm | 8 个量化推理 compute shader（Q4K/Q6K GEMV 与融合 GU、RMSNorm、RoPE、GQA Attention、SiLU-Mul、Argmax）已纳入基线；AGX 批处理提交 IPC（`g2d_kllm_map/submit`）可复用 | `system/libs/agx/shaders/`、`system/libs/agx/src/agx_kllm_shaders_gen.h`、`system/gui/drivers/g2dd`、`system/gui/libs/g2dclient` | 依赖模型运行时（`projects/kllm`）集成，基线仅保留最终 shader 与后端提交路径 |
| 音频 / 编解码 | CS42L84 codec（48/96k、ADC/DAC、插拔检测），TAS2764 功放（BOP/DVC/故障恢复），AOP/ADMAC RTKit；`/dev/sound0` 支持 PCM 8–192k、16/24/32-bit、播放/捕获、重采样与阻塞事件；DisplayPort 音频（SIO 通道 0x66）；桌面 wav/mp3/ogg 播放器可用 | `system/libs/bsp/bsp_i2c.c`、`bsp_cs42l84.c`、`bsp_tas2764.c`、`bsp_aop.c`、`bsp_admac.c`、`system/drivers/m4soundd/` | 真实耳机/耳麦/麦克风的听感与物理热插拔待现场验收；DP 音频听感待确认 |
| 视频解码（AVD） | AVD 固件/42-bit DART/VP-PP FIFO；H.264、HEVC、VP9 硬件解码；VideoPlayer 通过 `/dev/avd` 走硬件后端并支持软件回退 | `system/drivers/m4avdd/`、`system/bin/avd_*`、`system/bin/hevc/` | HEVC/H.264 硬件输出与参考解码 Y 平面一致（UV 存在少量舍入差）；更多 codec/profile 需按需扩展 |
| WiFi（BCM4388） | PCIe 枚举、SMC 上电、DART 19-stream、固件/CLM/TXCAP 下载、msgbuf/dcmd/event、扫描/WPA2 关联、flow ring 收发、DHCP；`netd` 提供 `/dev/net0` | `system/drivers/wlan/`、`system/drivers/net/`、`system/libs/bsp/bsp_wlan*`、`system/libs/bsp/bsp_m4_dart_shared.c` | 凭据不入库，`network.json` 为空模板；WiFi 功耗/射频校准未做长期压力测试 |
| 有线以太网（tg3） | PHY/MMIO 初始化，DMA 环队列，PHY loopback 帧收发校验通过 | `system/libs/bsp/bsp_eth.c`、`system/drivers/net/` | 持久 `init.rd` 当前仅启动 `wland` 并将 `netd` 绑定到 `/dev/wl0`（`netd` 为单网卡模型），有线网卡尚未接入启动路径；物理网线 link up/DHCP 待复测 |
| 蓝牙（BCM4388） | BT function 固件加载、RTI/context、HCI event/ACL、WiFi/BT 共享 DART；`btd` + HID 键鼠消费者可运行；LE/classic 扫描切片 | `system/libs/bsp/bsp_bt.c`、`system/drivers/m4/btd`（板级驱动）、共享 `system/gui/drivers/hid_*` | Magic Mouse 需进入配对广播态后验证 HID 配对；长时间连接稳定性未做 |
| USB Host（DWC3 / xHCI） | 4 个控制器（前部 ATC2 + 后部 ATC0/1/3）初始化，DP 占用 ATC3/ATC1 时走 USB2-only host，根端口 Apple USB2/3 Hub 枚举；HID 键盘/鼠标输入与 USB MSC/FAT32 路径 | `system/libs/bsp/bsp_usb*`、`system/libs/bsp/bsp_xhci*`、`system/drivers/m4/usbhostd`、`system/drivers/m4/hid_*` | USB2 DP-port 外设、物理热插拔、更多 USB 设备类别需现场验证 |
| USB-C / PD / ACIO | SN201202X 三端口（Back-middle/left/right）attach 去抖、角色切换、PD 合约与电压电流查询、partner identity；Back-right DP 4 lanes（HBR2 4K@60 / HBR3 5120x2160@60）；Back-middle/Back-left ACIO RTKit 启动、根交换机与拓扑枚举 | `system/libs/bsp/bsp_usbc*.c`、`bsp_usbpd.c`、`bsp_ac**.c`（见 `system/libs/bsp/`）、`system/drivers/displayd` | 真实 USB4/TB 设备、tunnel/连接管理器、物理热插拔待现场验证 |
| 电源 / 传感器 | SMC RTKit 初始化/读写/传感器查询，SPMI PMU，`powerd` 负责重启、WD1 保活与平台复位 | `system/libs/bsp/bsp_smc*`、`bsp_spmi*`、`system/drivers/powerd/` | SMC 关机路径需要现场按键恢复验证；深度电源状态未实现 |
| 输入 / 桌面 | X 服务器、窗口管理器 `misa`、`xlauncher`、`statusbar`、字体、虚拟键鼠、SSH | 共享 `system/xwin/`、`system/gui/`；板级配置 `system/etc/xwin/` | 基线桌面不自动启动 cube/system monitor 等演示/监控程序；输入法仅保留 `xim_none` |
| ANE / 神经引擎 | 尚未启用 | — | 不在当前基线范围，后续单独规划 |

## 网络配置说明

`hardwares/apple/m4/system/drivers/wlan/network.json` 与构建输出中的同名文件均为空配置模板：

```json
{
    "network":[
    ]
}
```

实际 WiFi SSID/密码只允许在部署时注入本地 rootfs 镜像或目标 rootfs，不得写入仓库、文档或脚本。
