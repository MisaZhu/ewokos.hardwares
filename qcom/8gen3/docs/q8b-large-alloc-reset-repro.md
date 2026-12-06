# Q8B 大内存组合触发静默硬复位 —— 现象级重现

日期：2026-12-01
平台：Radxa Dragon Q8B（SC8280XP / Adreno 690），EwokOS aarch64，16K 页
状态：**根因已实证为供电问题**（平台侧确认，非软件）。更换供电环境后，原板
XAJWV44P 上 Llama-3.2-1B 与 Qwen3-4B 均恢复正常。

本文保留现象、最小复现与隔离矩阵，作为"大内存组合会把供电不足暴露成静默硬复位"
的记录。**不要**据此去改内核内存管理——第 8 节当初的怀疑方向（page_move）已被否定。

---

## 1. 现象

运行到某个大内存组合时，**整个 SoC 静默硬复位**：

- 串口没有任何 fault dump、没有内核打印、没有进程退出信息；
- 最后一行应用输出之后约 0.5–1.4 s，直接出现全新的 `PBL/SBL` 启动日志；
- 复位由 EUD/EDL 守护自动发起（`eud_hw_status` 的"已自动重启"计数递增）；
- TFTP 载荷不变 ⇒ 复位后同一 profile 从头再跑 ⇒ **崩溃-复位循环**。
  打断办法：把 TFTP 载荷换成不含大分配的纯自检载荷。

应用侧最后可见的输出（最小复现里）：

```
full 208 MB: h2d
full 208 MB: launch grid=16
<无 OK，直接 PBL 重启>
```

---

## 2. 最小复现

### 2.1 触发组合

**同一进程内同时具备**下面四项时触发：

1. 主机侧 `malloc(215 MB)` 并逐字节填充，**且保持存活不释放**；
2. 设备侧 `kuMemAlloc(215 MB)`；
3. `kuMemcpyHtoD` 把主机缓冲整块拷进设备缓冲；
4. 在该设备缓冲上跑 `q6k_gemv`，`n=128256, k=2048`（Q6_K，权重 215,470,080 B），
   grid=16 × block=256，连续 16 次 launch。

去掉任意一项都不触发（见第 3 节隔离矩阵）。

### 2.2 代码钩子

`machines/qcom/8gen3/system/libs/kuda/test/vec_add.c` 的 `run_bench_alloc()`
（本次新增的测量函数）。环境变量开关：

| 变量 | 作用 |
|---|---|
| `KUDA_BENCH_ALLOC=1` | 启用逐尺寸扫描（32/64/96/128/160/192/208/215/224/256 MB） |
| `KUDA_BENCH_ALLOC_HOST=1` | 改走主机 malloc + 填充 |
| `KUDA_BENCH_ALLOC_GEMV=1` | 设备 memset 后加 GEMV 计算 |
| `KUDA_BENCH_ALLOC_H2D=1` | 主机 + 设备 + HtoD（拷完即释放） |
| **`KUDA_BENCH_ALLOC_FULL=1`** | **完整复刻：主机存活 + 设备 + HtoD + 16 次 launch** |
| `KUDA_BENCH_FULL_CLEANX=1` | FULL 下把 x 换成合法浮点（否则用主机字节模式当 x） |
| `KUDA_BENCH_FILTER=none` | 跳过常规 bench，只跑扫描 |

### 2.3 启动 profile

```
@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/ramfsd            /tmp
@/bin/ipcserv /drivers/8gen3/uartd        /dev/tty0
@set_stdio /dev/tty0
@export ADRENO_ENABLE=1
@/bin/ipcserv /drivers/8gen3/g2dd        /dev/g2d
@cd /tmp
@export KUDA_BENCH_FILTER=none
@export KUDA_BENCH_ALLOC=1
@export KUDA_BENCH_ALLOC_HOST=1
@export KUDA_BENCH_ALLOC_FULL=1
@/bin/kuda_vec_add /lib/kuda/ops.q8b --bench
@/bin/devcmd /dev/g2d submit
```

构建与部署（内核 + 用户态照常，测试二进制自上游起是独立目标）：

```sh
export PATH="$PATH:$HOME/toolchain/arm-gnu-toolchain-14.3.rel1-darwin-arm64-aarch64-none-elf/bin"
make -C machines/qcom/8gen3/system/libs/kuda test HW=8gen3 ARCH=aarch64 \
     HOST_CC=/tmp/q8b-kuda-host-cc
cp -p system/build_aarch64/8gen3/rootfs/bin/kuda_vec_add \
      machines/qcom/8gen3/system/build_aarch64/bin/kuda_vec_add
# 打包 initramfs 并覆盖 TFTP，然后复位（勿在板子读 TFTP 时覆盖载荷）
```

### 2.4 另一条更短的复现（不需要新代码）

现成 bench 里就有触发点，`q6k_lm_head` 那条：

```
@export KUDA_BENCH_FILTER=lm_head
@/bin/kuda_vec_add /lib/kuda/ops.q8b --bench
```

现象：一条 bench 都不打印就复位。跑全量 bench（不设 filter）则稳定停在
`q6k_qo` 之后、`q6k_lm_head` 之前——`run_bench` 对该条正是
`malloc(215MB)` → 填充 → `kuMemAlloc` → `HtoD` → 16 次 launch。

---

## 3. 隔离矩阵（同一块板，全部已测）

| 组合 | 结果 |
|---|---|
| 设备分配 32→256 MB + GPU memset + 读回，逐个释放 | **全过** |
| 上一条 + 在 215 MB 上跑 q6k_gemv（n=134192，比 lm_head 更大） | **全过** |
| 主机 malloc 32→256 MB + 逐字节填充 | **全过** |
| 主机 256 MB + 设备 256 MB + HtoD（拷完释放） | **全过** |
| **主机存活 + 设备 + HtoD + 16 次 launch（FULL）** | **崩** |
| 现成 bench 只跑 `q6k_lm_head` | **崩** |
| 微型合成模型 `llm --selftest`（ramfs，无 NFS） | 全过 |
| ≤50 MB 的常规 GPU 运算与全套算子自检 | 全过 |

所以：**不是分配、不是拷贝、不是内核计算、不是尺寸本身**，而是四者共存。

---

## 4. 间歇性

同一载荷、同一顺序，`KUDA_BENCH_FULL_CLEANX=1` 下按启动分组：

```
boot 0,1,2,4:  208MB h2d → launch → 崩
boot 3:        208 OK → 215 OK → 224 OK → 256 launch → 崩
```

有时连过三档、有时第一档就崩 ⇒ **内存布局/压力相关**，不是确定性的内容或尺寸阈值。
这也是为什么早期把它误判成"215 MB 单块分配必崩"。

---

## 5. 已排除项（都做过实测或源码核实）

| 假设 | 排除依据 |
|---|---|
| 本次投机解码改动（step2 / n-gram / 批量核） | 旧 llm + 旧 20 核镜像同样崩 |
| 本次内核内存改动（shm 越过 4GB / 4GB 窗口） | 回退到改前内核（sha `c0f71bb2`）+ `contig_phy_range=2G` 同样崩 |
| NFS / 网卡通路 | 不含 llm、不走 NFS 的纯 bench 同样崩 |
| KV cache 规模 | ctx 2048→128（KV 134 MB→8 MB）同样崩 |
| 寄存器 MMIO 缺 dev 属性 | 审计：全部寄存器/BAR 走 `SYS_MEM_MAP` → `PTE_ATTR_DEV`，无遗漏 |
| RAM 空洞被当可分配内存 | `kalloc_arch` 只发布 UEFI 可用描述符；占用位图 `memset(_page_busy,0xff,…)` 初始全占用（`kalloc.c:59`），空洞页从不进空闲链表 |
| 固件保留区被截断丢弃 | loader 收集非可用描述符进 `_bi.resv[]`，内核再排除；非可用描述符本来就不发布，双重保障 |
| 显示扫描出 carveout 漏排除 | **确有漏排除**（见第 6 节），补上后仍崩，非主因 |

---

## 6. 顺带发现的一处真实漏排除（已修，非本故障主因）

`efi/main.c:638` 记载本 SoC 家族在 **[0xc6200000, 0xc8600000) 保留 36 MiB** 作扫描出，
但内核的排除尺寸取当前 GOP 模式：`hw_info_arch.c` 的
`qcom8gen3_fb_size = fb_pitch * fb_height`。

| 单元 | GOP 模式 | 实际排除 | 漏掉 |
|---|---|---|---|
| XAJWV44P | 1920×1080 pitch 7680 | 8.29 MB | 27.7 MB |
| H4COCZ50 | 720×720 pitch 2880 | 2.07 MB | 34 MB |

那个 36 MiB 常量（`QCOM8GEN3_RESV_FB_*`）只用于 proxy-GOP 探测路径（GOP base 为 0 的
gaokun3/TW220），GOP 报真实基址时用不上。已在 `memory_exclusions()` 里对命中该基址的
情况无条件排除整块 36 MiB；板测确认**不解决本故障**。

---

## 7. 测过的板卡单元

| SoC 序列号 | EEPROM SN | 版本 | RAM | DDR 最高使能 | 本故障 |
|---|---|---|---|---|---|
| `587dee55` | XAJWV44P | V1.306 | 8 GB（两段） | 1708 MHz | **不现**（Llama 50.7 / Qwen3-4B 2.32 GiB 均跑通） |
| `3d97b18f` | H4COCZ50 | V1.305 | 8 GB（两段，同上） | 1708 MHz | 复现 |
| `8cf1dfb1` | TH4AVLEX | V1.306 | **4 GB（三段）** | **2092 MHz** | 复现 |

判同板务必用 SoC 序列号 + EEPROM SN，不要用 MAC。

---

## 8. 结论更正

早期把现象归因为"内核大内存连续分配/页迁移（page_move）"，**该方向已被否定**：
平台侧实证为供电问题，更换供电环境后同一软件栈在原板上跑通真实双模型。

第 3 节的隔离矩阵仍然有效，但它的正确解读是：**大内存组合抬高了瞬时功耗**，
把供电余量不足暴露出来；各层单独跑功耗较低所以都过。这解释了为什么故障与
软件版本无关、却与板卡单元和负载组合相关，也解释了间歇性。

第 6 节那处 36 MiB 扫描出漏排除是独立的真实缺陷（排除尺寸取当前 GOP 模式而非
固定保留区），与本故障无关；该改动已按平台侧要求回退，未进入提交。
