# Q8B KUDA GEMV 优化记录（Adreno 690）

本文记录 2026-11-30 / 12-01 这一轮 Q8B（Radxa Dragon Q8B，SC8280XP / Adreno 690）上 KUDA
算子与 llm 推理的优化步骤、板测结论和剩余空间。部署与测试方法见
`q8b-kuda-test-flow.md`，本文只记结果和判断依据。

数据分两类：**已测**为板卡串口实测；**推断**为由实测反算或源码分析，未直接测量。
对比表只放实测值，多轮先平均再入表。

## 1. 当前状态

参照模型 Llama-3.2-1B-Instruct Q4_K_M（807 MB，16 层，embd 2048，ffn 8192，vocab 128256），
固定提示 `Count from 1 to 30 separated by commas.`，`--temp 0 --ctx 2048 --ignore-eos`。

| 项目 | 值 | 类别 |
|---|---|---|
| decode 16 token | 50.77 / 50.62 tok/s（同一启动两轮） | 已测 |
| decode 96 token | 50.31 tok/s | 已测 |
| prefill 21 token | 317 ms | 已测 |
| 每 step | 19.5 ms | 已测（295 ms / 15 step） |
| 每 token 权重读取量 | 799 MB | 已测（模型张量尺寸求和） |
| 本机流式带宽参照 vec_add | 46.69 GB/s | 已测 |
| 流式上限 | 17.1 ms/step，58.6 tok/s | 推断（799 MB ÷ 46.69 GB/s） |
| 当前完成度 | 86.5% | 推断 |

vec_add 读写各一份，GEMV 只读，所以这个上限是参照而不是硬件理论峰值。

## 2. 优化步骤与结论

每一步都先过全部数值对拍，再采性能数据；候选出现回归即回退。

### 2.1 提交路径（已提交）

| 步骤 | 做法 | 同一启动 A/B（已测） |
|---|---|---|
| 批量 + 延迟回收 | ≤128 workgroup 的 launch 暂存客户端，随下一个大 launch 或同步点一次 IPC 发出；敲门铃即返回 | 见 test-flow 第 10 节 |
| 串联提交 chain | 同一批次的 launch 构建进同一个 IB，一个门铃一个 fence；上一次提交仍在执行时就开始构建 | chain 1 = 49.12 / chain 0 = 48.45 / chain 1 = 49.10 tok/s |
| ring 排队 | 上一次延迟提交未回收时，用第二个暂存 IB 和 fence 先入队敲门铃，再等上一次 | queue 1 = 49.60 / queue 0 = 49.07 / queue 1 = 49.59 tok/s |

三次 A/B 各自同一启动，文本一致。chain 2（链内后续 launch 省 `CACHE_INVALIDATE`）与 chain 1
测不出差别。大 launch 也排进批次（`KUDA_Q8B_BATCH_ALL`）会丢重叠，不采纳。

提交号：`06761d3f`（chain）、`838bb0e8`（ring 排队）、主仓 `b534c4906` / `98b65a225` / `8aed96dc9`。

### 2.2 GEMV shader（已提交 `4f1a4e3c`、`98efa6bd`）

结构：每 workgroup 64 lane 分 lane 组；Q4_K 块头由每段一个 lane 解码进 shared，8 个 lane 读回；
行内求和分级进行；K-split 缩短单 wave 循环。四个 shader 由 `tools/gen_gemv.py` 生成。

本轮（v23 → v24）改动与效果，三轮平均，单位 GB/s（已测）：

| 融合形状 | v23 | v24 | 改动 |
|---|---|---|---|
| q4k3_gateup 16384×2048 | 40.72 | 42.94 | 每 lane 组 8 行、不分段（原 4 行分 2 段） |
| q4k3_qkv 3072×2048 | 35.19 | 36.21 | 同上 |
| q4k3_qk 2560×2048 | 34.04 | 34.64 | 同上 |
| q6k3_qkv 3072×2048 | 30.76 | 37.64 | 行偏移一次乘法加增量 + 分段边界提到 pass 循环外 |

单权重 Q6_K 只做行偏移增量化，大形状快约 1%（32768×2048：1.229 → 1.218 ms）；
四个 shader 的 y 写回由单次循环改成 `if`。单权重 Q4_K 结构不变——同样的增量化在它上面慢约 2%。

端到端（同一启动）：v24 = 50.77 / v23 = 49.60 / v24 = 50.62 tok/s。该模型不使用 Q6_K 融合核，
所以端到端收益只来自 Q4_K 融合部分。

**单权重与融合必须分开测**：同一改动在两者上方向可以相反（Q6_K 的循环外提、Q4_K 的行偏移增量化都是）。
`KUDA_BENCH_FILTER=scan` 只覆盖单权重，融合要用 `k3_`（输出单位 GB/s）。

### 2.3 装机镜像最终验证（已测）

- 七种模式对拍全 PASS：默认、`submit chain 0`、`chain 2`、`submit queue 0`、`KUDA_Q8B_BATCH=0`、`KUDA_Q8B_SYNC=1`；`err=0 spin_fail=0`。
- `llm --selftest` 全家族回归：llama / mistral / qwen2 / qwen3 / gemma / gemma2 / phi3 各 F32 + 量化，
  加 llama F32/量化长序列（ctx=100）——**296 通过、16 失败**。
- 16 条失败全是量化家族 embd=256 的 `batch==incr`，差值 1.1e-5 ~ 1.2e-4 对 1e-5 容差；
  **v23 同一启动跑出逐项相同的失败集合**，属既有问题。对 double 参考的 logits、token argmax、长序列检查全过。未放宽容差。

### 2.4 关键 bench（v24 装机镜像，已测）

| 算子 | ms/iter | GB/s |
|---|---|---|
| vec_add 4M | 1.078 | 46.69 |
| gemv_f32 4096×2048 | 0.792 | 42.37 |
| q4k_gemv 32768×2048 | 0.900 | 42.11 |
| q6k_gemv 32768×2048 | 1.218 | 45.32 |
| q6k_lm_head 128256×2048 | 4.726 | 45.70 |
| q4k3_gateup 16384×2048 | 0.439 | 42.98 |
| q4k3_qkv 3072×2048 | 0.097 | 36.41 |
| q6k3_qkv 3072×2048 | 0.137 | 37.72 |
| q4k_down_8k 2048×8192 | 0.233 | 40.72 |
| q6k_down_8k 2048×8192 | 0.344 | 40.16 |

小算子（含每次约 6.4 µs 的 IPC 往返，`op_ipc_null` 实测）：
rmsnorm 15.1 µs、add_rmsnorm 14.3、silu_mul 9.6、rope_qk 9.8、attention_decode(plen=30) 18.0、
argmax_f32(128256) 67.3、q6k_row 11.4、vec_add(2048) 8.1。

## 3. 剩余空间

每 step 19.5 ms 对流式上限 17.1 ms，差 2.4 ms。分解（**推断**，由上面的 bench 反算）：

| 项 | 量级 | 依据 |
|---|---|---|
| GEMV 带宽不足 | 约 1.2 ms | 各核 42–45 GB/s 对 46.69 GB/s，按实际读取量加权 |
| 小算子 GPU 时间 | 约 0.7 ms | 按 `--prof` 的每 step 次数（rmsnorm 33、attention 16、rope 16、add/mul/silu 约 24、argmax 1）各减去 6.4 µs 的 IPC 地板 |
| 每次 launch 的 GPU 侧固定开销 | 约 0.5 ms | 每 step 72 次 GEMV（q4k 56、q6k 16）加 lm_head，× 约 7 µs |

launch 次数取自 v23 的 `--prof`（36 step 累计除以 36）。

把各 GEMV 的 bench 值按模型结构相加约 19.4 ms，与实测 19.5 ms 接近；但 bench 每次都同步、
含 IPC 往返，真实运行里这部分被批量/串联/排队掩盖，所以这个和只能当上界核对，不是严格分解。
主机侧空档没有直接测量手段（驱动 profile 会关掉排队）。

三块里**小算子是延迟受限**，不是 lane 不够也不是 barrier 太多——见第 4 节的否定项。
GEMV 已接近各自实测带宽，继续压要么减少读取字节，要么改数据布局。

## 4. 已否定项（已测，不要重试）

### 提交路径
- 对所有 dispatch 省 `CACHE_INVALIDATE`：`gemv+rms` 对拍失败，llm 也没变快。
- 逐项去掉 `WAIT_FOR_IDLE`、静态寄存器表、`SET_MARKER`、shader 预载：测不出差别。
- 重复发 dispatch 各段状态：测不出增加；重复 `CP_EXEC_CS` 时 vec_add 只多 0.8 µs、rmsnorm 6 µs、attention 9 µs。
  所以"每次 dispatch 固定 7 µs"不在 GPU 的状态设置上。
- chain 2、大 launch 也进批次：无收益或丢重叠。

### GEMV shader
- 每 lane 更多权重字（W=2/4）：寄存器 12 升到 16–32，全部更慢。
- Q4_K 单权重：行偏移增量化慢约 2%；手工外提循环不变量让块内循环变长、更慢；R=8 分 2 段更慢。
- Q4_K 融合：R=16（寄存器 32）更慢；R=4 不分段更慢；头部表段长 4/8 明显更慢（gate/up 42.9 → 36.8 / 33.9 GB/s）；行偏移增量化无差别。
- Q6_K：单权重照搬融合版的循环外提更慢；K-split 改 1 或 2 段全面更慢。
- `mul + add` 合成 `mad`：无收益。
- 把 min 项从 Q4_K 内循环挪到块头解码 lane：测量镜像显示上限只有 3%（K=2048），K=8192 反而更慢，不值得改结构。

### 小算子
- argmax 每 lane 读 16 个而不是 8 个：67.3 → 73.2 µs。
- argmax 加大 workgroup：512 线程 60.5 µs（只值约 0.03%/step），1024 线程 74.3 µs。
  需要同时放宽 `kuda/src/image.c`、`bsp_cl.c`、`g2dd.c` 三处的 256 上限（驱动本身允许 1024），
  收益太小且动共享驱动，已全部回退。
- attention decode 把一个位置的点积分给 2 / 4 个 lane：18.7 → 19.2 / 19.9 µs。
- rmsnorm 去掉第二个 barrier（各 lane 冗余求和）或改成 32 lane 单 wave：15.4 → 15.5 / 19.0 µs。

### 测量方法上的坑
- 每 pass 少写约 55 条指令槽并不等于变快：Q4_K 的时间不由指令条数决定。
  用只去掉某一类读取的测量镜像分解 32768×2048（0.900 ms）：去掉权重读取省 25%、x 读取省 9%、
  块头读取省 3%、shared 读取省 7%，四类全去掉仍要 0.427 ms（纯运算和 barrier）。
- 等价源码改写会让寄存器数在 12/16 之间跳，生成后必须核对反汇编的寄存器数和 `max_waves`，并以板测为准。

## 5. 平台内存布局（2026-12-01 已改）

改前 Qwen3-4B 跑不起来：引擎首个大缓冲是 logits（151936×2560×4 = 302 MB），空池时也分配失败。
三道限制叠加：

1. BSP `arch_dma_range()` 把 top 钳在 4 GB（`kernel/bsp/hw_info_arch.c`），本机低 bank 只有
   `sys_dma_base 0x90bc4000 ~ 0x100000000` = 1780 MB，中间还隔着 RAM 空洞。
2. shm 虚拟窗口 `SHM_MAX_SIZE` = `CONTIG_PHY_RANGE_DEFAULT` = 1 GB（编译期）。
3. `kernel.conf` 的 `contig_phy_range` 是地址跨度上限，原为 2G。

改法（按主控实际位宽划分，不是整体放开）：

- Adreno 全链路 64 位可用：SMMU TCR2 PASIZE 40 位、L1 identity 块覆盖 [0,64GB)、
  BO/ring/IB/fence 地址寄存器都写 lo+hi。所以 **shm 可以越过 4 GB**。
- 32 位主控仍走 `sys_dma`：SDCC ADMA 地址字段是 32 位、XHCI 未开 AC64、WLAN arena 有显式
  >4GB 拒绝、NVMe PRP 与 DSI 发送缓冲同样。BSP 改为在 `arch_reserve_memory_pools()` 里
  自己发布低 4 GB 的 `sys_dma`，不再由 `arch_dma_range()` 推导。
- `arch_dma_range()` 返回全部 DRAM；`arch_relocate_dma_high()` 返回 1，shm 段从 4 GB 以上取。
- `CONTIG_PHY_RANGE_DEFAULT` 提到 4 GB（`kernel/make.bsp`），shm 窗口随之 1 GB → 4 GB；
  `kernel.conf` `contig_phy_range` 2G → 4G。
- 显示不受影响：GOP 扫描出是 CPU memcpy，DSI 的 TX 缓冲走 `dma_alloc`。

改后实测：

| 模型 | 设备占用 | prefill(20 tok) | decode |
|---|---|---|---|
| Llama-3.2-1B Q4_K_M | 0.74 GiB | 317 ms | 50.79 tok/s（改前 50.77，无回归） |
| Qwen3-4B Q4_K_M | 2.32 GiB | 1114 ms | 15.58 / 15.60 / 15.84 / 15.85 tok/s |

Qwen3-4B 每 token 权重读取约 2.26 GB，按 42 GB/s 算是 54 ms/token，实测 64 ms/token，
与带宽账吻合（推断）。ctx 512 时 KV cache 约 148 MB；ctx 2048 会涨到约 590 MB，
加上权重和 logits 接近 4 GB 窗口上限，更大 ctx 需要再抬窗口。

**未复现的异常**：一次启动里第二轮 96 token 跑出 4.50 tok/s，且同样 20 token 的 prefill
从 1114 ms 变成 4133 ms（整轮系统性变慢，不是长序列所致）。换顺序、按原顺序各复现一次
均正常，六轮里仅此一次。原因未定位。

### 其他内存限制

- **同一启动内大块分配次数有限**：200 MB 以上的缓冲分配到第 3–4 次可能失败（日志 `alloc failed`）。
  需要大缓冲的测试放 profile 最前。改内存布局后 Qwen 连跑两轮（各 2.32 GiB）未再出现，
  但 Llama 侧的旧观察未重测。
- Qwen 权重 2.5 GB 经 NFS 加载约 8 分钟，安排超时按此计。

## 6. 回退点

- 源码：`98efa6bd` 之前即 v23；生成器与四个 shader 的 v23 副本在 `~/work/ewokos-backup/q8b-*-v23-20261201*`。
- 镜像：`q8b-ops-v23-20261201.q8b`、`q8b-ops-v24-20261201.q8b`；NFS 上保留 `ops-v23.q8b`、`ops-v24.q8b` 及本轮各候选。
- ring 排队前的 `adreno_ring.c` / `adreno_drv.h`：`q8b-prequeue-*`。
- PXE 载荷：测试结束已恢复 `8gen3/INITRAMFS.IMG` 为使用前的 v13（sha256 前缀 `728d4df6`）。