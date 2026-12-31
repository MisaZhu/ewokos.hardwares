# Orin 显示热插拔（HPD）实现说明

适用：`hardwares/nvidia/orin.nano`（Orin Nano DP 与 Orin NX HDMI/TMDS）。

## 架构

- **统一由 DCE 接管显示**：loader（`efi/main.c`）不再对 Orin NX 采用 UEFI 扫描输出
  （`board_scanout_adopt = 0`），两平台都由 loader 预留 4K FB，`fbdisplayd` 走
  `dceprobe` 的 DCE RPC bring-up 与 modeset 路径。
- **HPD 轮询**：`fbdisplayd` 的 DCE drain 线程每秒调用 `dce_hpd_poll()`：
  - `fbdisplayd.c`：`dce_drain_thread` 循环 `events_drain()` + `dce_hpd_poll()`；
  - `dceprobe.c`：用 `NV0073_CTRL_CMD_SYSTEM_GET_CONNECT_STATE (0x730108)` 查询连接位图，
    仅当连接状态变化时动作；轮询/重 modeset 期间置 `g_rpc_quiet=1` 静默 RPC 日志。
- **断开**：关闭 head（SOR `SET_CONTROL=0`、`HEAD_SET_DISPLAY_ID=0`、core UPDATE、等待 idle/armed）。
- **重连**：`dce_refresh_sink(id)` 根据 `OR_GET_INFO (0x73028b)` 的 protocol 区分 sink 类型并刷新：
  - DP（protocol 8/9，Orin Nano，displayId 0x100）：AUX 读 DPCD caps + AUX I2C EDID，保留原有
    8b/10b 链路训练、`DP_CTRL`、`DP_CONFIG_STREAM`、SOR `DP_A` 路径；
  - HDMI/TMDS（protocol 1/2/5，Orin NX，displayId 0x200）：用
    `NV0073_CTRL_CMD_SPECIFIC_GET_EDID_V2 (0x730245)` 读 EDID；在 head shutdown 之前调用
    `SET_HDMI_ENABLE (0x730273)`；SOR 协议写 `SINGLE_TMDS_A`（`0x101 = owner head0 | protocol 1<<8`，
    即按 `g_sink_proto<<8 | 1` 统一计算）；跳过 DP 链路训练/stream config；窗口 flip 后通过
    `SET_OD_PACKET (0x730288)` 发送 AVI InfoFrame（RGB 444，PB4=VIC，例如 4K30 VIC 95）。
- **可重复 modeset**：窗口通道只打开一次并复用；FB 映射/ctxdma 绑定只做一次（重连不清空 FB
  内容）；4KB pushbuffer 接近上限时回卷到偏移 0 并以 NOP 填充旧尾部。

## 踩坑

- `NV0073_CTRL_CMD_SPECIFIC_CTRL_HDMI (0x730274)` 在本固件上返回 31（无效）；HDMI 使能走
  `SET_HDMI_ENABLE`，视频/音频包走 `SET_OD_PACKET`。
- `SET_HDMI_ENABLE` 必须在 head shutdown / core UPDATE **之前**下发（对齐 nvkms
  `nvDpyUpdateHdmiPreModesetEvo` 顺序）；放在 shutdown 之后时，headless 启动后再热插 HDMI
  的首次 TMDS modeset 会让 core 通道卡在 busy `a00c0007`。
- NX 的模式受 `g_clk_disppll_khz`（默认 388MHz）限制：4K60 首选 DTD（533MHz）会被
  `pick_mode` 自适应到 CTA VIC 表内可承受的模式（实测 3840x2160@297MHz，VIC 95），并写入
  AVI InfoFrame。
- 上电带屏与无屏启动后热插均需验证；无屏时 loader 自分配 4K FB，`fbdisplayd` 先 headless
  bring-up，随后 HPD connect 完成首次 TMDS modeset。

## 验证状态

- Orin NX 16GB + HDMI（TMDS_A，displayId 0x200）+ RTL8822CE：板级验证通过（点亮、拔掉重插恢复、
  连续多次拔插正常）。
- Orin Nano + DP（DP_A，displayId 0x100）：共用同一 HPD 轮询与重 modeset 框架，DP 分支保留原
  已验证的链路训练/modeset 路径；当前无 Nano 硬件在场，热插拔行为尚未现场实测。
