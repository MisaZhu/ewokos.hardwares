# Q8B 全量重编与 Llama / Qwen 验证报表

日期：2026-12-01
平台：Radxa Dragon Q8B（SC8280XP / Adreno 690），8 GB DDR，EwokOS aarch64，16K 页
方法：PXE + TFTP 临时载荷，NFS 挂模型，串口取数。不写 SD/UFS，不改持久启动项。

数据分两类：**已测**为板卡串口实测；**推断**为由实测反算，未直接测量。

---

## 1. 结论摘要

| 项 | 结果 |
|---|---|
| 全量清理重编 | 通过（内核 + 整个用户态系统 + llm） |
| 重编产物一致性 | `ops.q8b` 与已提交 v24 镜像 **sha256 逐字节相同** |
| Llama-3.2-1B Q4_K_M | 16 token **50.70 tok/s**，96 token **50.20 tok/s** |
| Qwen3-4B Q4_K_M | 16 token **15.85 tok/s**，96 token **15.59 tok/s** |
| 合成回归 `llm --selftest` | **296 通过 / 16 失败**（既有基线，非本次引入） |
| 算子对拍 | 六种提交模式全 PASS，`err=0 spin_fail=0` |
| 生成文本 | 两个模型均正确 |

本轮之前 Qwen3-4B 在本板**完全跑不起来**（第一个 302 MB 缓冲就分配失败），
本轮通过按主控位宽划分 DMA/shm 地址范围解决。

---

## 2. 全量清理重编

### 2.1 步骤

```sh
export PATH="$PATH:$HOME/toolchain/arm-gnu-toolchain-14.3.rel1-darwin-arm64-aarch64-none-elf/bin"
M=machines/qcom/8gen3

# 备份既有产物（clean 会删除 staging 与 final 两个构建目录）
cp -Rp $M/system/build_aarch64 ~/work/ewokos-backup/q8b-pre-clean-20261201/machine-final
cp -Rp system/build_aarch64/8gen3 ~/work/ewokos-backup/q8b-pre-clean-20261201/staging

make -C $M/kernel clean HW=8gen3 ARCH=aarch64
make -C $M/system clean HW=8gen3 ARCH=aarch64
make -C $M/kernel HW=8gen3 ARCH=aarch64
```

用户态需要按下面的顺序补齐（原因见 2.2）：

```sh
export HW=8gen3 ARCH=aarch64 ARCH_VER=v8 PGL_G3D=yes BSP_LFLAGS="-lbsp -ladreno"
export PGL_G3D_COMPILER_DIR=$PWD/$M/system/libs/adrenocompiler
make -C $M/system kernel_heads ewok_heads platform_headers firmware_install HW=8gen3 ARCH=aarch64
make -C system/basic HW=8gen3 ARCH=aarch64
make -C $M/system x HW=8gen3 ARCH=aarch64 HOST_CC=/tmp/q8b-kuda-host-cc
for d in gguf tok engine; do make -C projects/llm/libs/$d HW=8gen3 ARCH=aarch64; done
make -C projects/llm/bin/llm HW=8gen3 ARCH=aarch64
```

### 2.2 清理后暴露的构建问题（既有，非本次改动引入）

| 现象 | 原因 | 处理 |
|---|---|---|
| `kuda_vec_add` 链接报 `cannot find -lg2dclient -lopenlibm -lewoksys -lgloss` | `basic_sys` 先 `make -C libs`（含 kuda）再 `make -C basic`，增量编译时这些库已存在所以看不出来 | 先单独构建 `system/basic`，再跑 `make x` |
| `init` 链接报 `undefined reference to bsp_sd_init` | 直接调共享目录时丢了机器 `make.inc` 导出的 `BSP_LFLAGS="-lbsp -ladreno"` | 调用前导出该变量 |
| host 编译器 `glcpp-parse.c` 报 `call to undeclared function 'yylex'` | 工作树里 parser 宏缺失（并行 WIP） | `HOST_CC=/tmp/q8b-kuda-host-cc` 包装器；注意是 `HOST_CC` 不是 `CC`（后者会覆盖交叉编译器） |
| `llm` 报 `llm.h / gguf.h: No such file` | 头文件由 `projects/llm/libs/{gguf,tok,engine}` 安装进 SDK，clean 后需按序重建 | 依次构建 gguf → tok → engine → bin/llm |

`make -k` 两遍不能解决第一条：`-k` 只影响目标间继续，不影响同一 recipe 内的顺序命令。

### 2.3 产物核对（sha256 前 20 位）

| 产物 | sha256 | 说明 |
|---|---|---|
| `kernel.bin` | `ee9e57f783ae10488ddb` | 与 TFTP `8gen3/KERNEL.BIN` 一致 |
| `lib/kuda/ops.q8b` | `93fd11ea52139f6fa3c6` | **与已提交 v24 镜像逐字节相同**，20 kernels / 93212 B |
| `drivers/8gen3/g2dd` | `1ac8cb9a64c64ff2cc23` | |
| `bin/llm` | `65c80ecc2136c7ad6506` | |

shader 镜像能被 clean 重编逐字节复现，说明生成器 + 编译器链是确定性的。

---

## 3. Llama-3.2-1B-Instruct Q4_K_M

模型 807 MB，16 层，embd 2048，ffn 8192，vocab 128256，ctx 2048。
提示 `Count from 1 to 30 separated by commas.`，`--temp 0 --ignore-eos`。

| 轮次 | tokens | prefill | decode | tok/s | 文本 |
|---|---|---|---|---|---|
| 1 | 16 | 318 ms | 296 ms | 50.70 | `Here is the count from 1 to 30, separated by commas:` + `1` |
| 2 | 96 | 318 ms | 1892 ms | 50.20 | 完整数到 27 |

设备占用 0.74 GiB。每 step 19.7 ms。

### 算子对拍（六种模式，全 PASS）

默认（chain 1 / queue 1）、`submit chain 0`、`submit chain 2`、`submit queue 0`、
`KUDA_Q8B_BATCH=0`、`KUDA_Q8B_SYNC=1`。最终 `err=0 spin_fail=0`。

### 合成回归 `llm --selftest`

llama / mistral / qwen2 / qwen3 / gemma / gemma2 / phi3 各 F32 + 量化，
加 llama F32/量化长序列（ctx=100）：**296 通过 / 16 失败**。

16 条失败全是量化家族 embd=256 的 `batch==incr`，差值 1.1e-5 ~ 1.2e-4 对 1e-5 容差。
此前用 v23 镜像在同一启动跑出**逐项相同**的失败集合，属既有问题。
对 double 参考的 logits、token argmax、长序列检查全过。**未放宽容差**。

### 关键 bench（重编后，已测）

| 算子 | ms/iter | GB/s |
|---|---|---|
| vec_add 4M | 1.074 | 46.84 |
| gemv_f32 4096×2048 | 0.792 | 42.39 |
| q4k_gemv 32768×2048 | 0.900 | 42.11 |
| q6k_gemv 32768×2048 | 1.219 | 45.28 |
| q6k_lm_head 128256×2048 | 4.727 | 45.69 |
| q4k3_gateup 16384×2048 | 0.439 | 42.95 |
| q4k3_qkv 3072×2048 | 0.098 | 36.26 |
| q4k3_qk 2560×2048 | 0.084 | 35.06 |
| q6k3_qkv 3072×2048 | 0.137 | 37.65 |
| q4k_down_8k 2048×8192 | 0.232 | 40.80 |
| q6k_down_8k 2048×8192 | 0.344 | 40.11 |

小算子（含每次约 7.9 µs 的 IPC 往返）：rmsnorm 15.1 µs、add_rmsnorm 14.3、silu_mul 9.6、
rope_qk 9.9、attention_decode(plen=30) 18.3、argmax_f32(128256) 67.1、q6k_row 11.7。

与重编前逐项一致（差异在噪声内）。

---

## 4. Qwen3-4B-Instruct-2507 Q4_K_M

模型 2.5 GB，36 层，embd 2560，heads 32/8，hd 128，vocab 151936，ctx 512。
经 NFS 加载约 8 分钟。

| 轮次 | tokens | prefill | decode | tok/s | 文本 |
|---|---|---|---|---|---|
| 1 | 16 | 1113 ms | 946 ms | 15.85 | `1, 2, 3, 4, 5, 6` |
| 2 | 96 | 1114 ms | 6094 ms | 15.59 | `1, 2, ... 26, 2` |

设备占用 **2.32 GiB**，`err=0 spin_fail=0`，无分配失败。

每 token 权重读取约 2.26 GB，按 42 GB/s 算是 54 ms/token，实测 64 ms/token，
与带宽账吻合（**推断**）。

### 历史六轮汇总（内存改动后、全量重编前后）

| 启动 | 顺序 | 16 token | 96 token |
|---|---|---|---|
| A | 16 → 96 | 15.85 | **4.50**（异常） |
| B | 96 → 16 | 15.85 | 15.60 |
| C | 16 → 96 | 15.84 | 15.58 |
| D（全量重编后） | 16 → 96 | 15.85 | 15.59 |

**未复现的异常**：启动 A 第二轮 96 token 跑出 4.50 tok/s，且同样 20 token 的 prefill
从 1114 ms 变成 4133 ms —— 整轮系统性变慢，不是长序列所致。换顺序、按原顺序、
全量重编后各复现一次均正常。原因未定位。

---

## 5. 本轮的平台改动：扩大可用 DDR

### 5.1 改前的三道限制

1. BSP `arch_dma_range()` 把 top 钳在 4 GB。本机低 bank 只有
   `sys_dma_base 0x90bc4000 ~ 0x100000000` = 1780 MB，中间还隔着 RAM 空洞。
2. shm 虚拟窗口 `SHM_MAX_SIZE` = `CONTIG_PHY_RANGE_DEFAULT` = 1 GB（编译期）。
3. `kernel.conf` 的 `contig_phy_range` 是地址跨度上限，原为 2G。

Qwen3-4B 的首个大缓冲是 logits（151936×2560×4 = 302 MB），空池时也分配失败。

### 5.2 按主控实际位宽划分（不是整体放开）

审计结论：

| 主控 | 地址能力 | 处理 |
|---|---|---|
| Adreno GPU | SMMU TCR2 PASIZE 40 位、L1 identity 覆盖 [0,64GB)、BO/ring/IB/fence 全写 lo+hi | **可越过 4 GB** |
| 以太网 TC956x/XGMAC | 描述符 36 位 | 可越过 |
| SDCC ADMA | 地址字段 32 位、`ADMA_ADDRESS_HI` 硬编码 0 | 必须低 4 GB |
| XHCI | 未检查/未设置 AC64 | 必须低 4 GB |
| WLAN MHI/CE/DP | 寄存器 40 位，但各 arena 有显式 >4GB 拒绝 | 必须低 4 GB |
| NVMe PRP / DSI TX | 显式 >4GB 拒绝 | 必须低 4 GB |

改法：

- `arch_dma_range()` 返回全部 DRAM（去掉 4 GB 钳位）。
- BSP 在 `arch_reserve_memory_pools()` 里**自己发布低 4 GB 的 `sys_dma`**，
  不再由 `arch_dma_range()` 推导 —— `dma_alloc` 的使用者全部保持 32 位可达。
- `arch_relocate_dma_high()` 返回 1，shm 物理段从 4 GB 以上取。
- `CONTIG_PHY_RANGE_DEFAULT` 提到 4 GB（`kernel/make.bsp`），shm 窗口 1 GB → 4 GB。
- `kernel.conf` `contig_phy_range` 2G → 4G。

显示不受影响：GOP 扫描出是 CPU memcpy，DSI 的 TX 缓冲走 `dma_alloc`。

改动文件：`kernel/bsp/hw_info_arch.c`、`kernel/make.bsp`、
`system/etc/basic/kernel/kernel.conf`。**尚未提交**。

### 5.3 容量边界

ctx 512 时 Qwen KV cache 约 148 MB；ctx 2048 会涨到约 590 MB，
加上权重 2.32 GiB 和 logits 302 MB 接近 4 GB 窗口上限。更大 ctx 需要再抬窗口。

---

## 6. 剩余空间（Llama，推断）

每 step 19.7 ms 对流式参照 17.1 ms（799 MB ÷ 46.84 GB/s），差 2.6 ms：

| 项 | 量级 | 依据 |
|---|---|---|
| GEMV 带宽不足 | 约 1.2 ms | 各核 42–45 GB/s 对 46.84 GB/s，按读取量加权 |
| 小算子 GPU 时间 | 约 0.7 ms | 按 `--prof` 每 step 次数各减去 IPC 地板 |
| 每次 launch 的 GPU 侧固定开销 | 约 0.5 ms | 每 step 72 次 GEMV + lm_head，× 约 7 µs |

小算子是**延迟受限**，加 lane、减 barrier 都无效（见优化记录的否定项）。
GEMV 已接近各自实测带宽，继续压需要减少读取字节或改数据布局。

---

## 7. 测试过程中的环境偶发

| 现象 | 出现次数 | 判断 |
|---|---|---|
| `PXE-E18: Server response timeout` | 1 | 主机网口/PXE 引擎正常，重跑即好 |
| `no 1179:0220 endpoint; firmware PCIe state absent` → 网卡未起、NFS 挂载失败 | 1 | 固件侧 PCIe 枚举缺失，同内核前后均正常，重跑即好 |
| Qwen 单轮 4.50 tok/s | 1 / 8 轮 | 未复现，见第 4 节 |

---

## 8. 当前状态与回退点

- TFTP `8gen3/KERNEL.BIN` = 新内核 `ee9e57f7`；改前的 `c0f71bb2` 备份在
  `~/work/ewokos-backup/q8b-KERNEL-pre4gb-20261201.BIN`。
- TFTP `8gen3/INITRAMFS.IMG` = 本轮 Qwen 测试载荷。使用前的 v13 载荷 sha 前缀 `728d4df6`。
- 清理前的完整构建产物：`~/work/ewokos-backup/q8b-pre-clean-20261201/`（178 MB）。
- 已提交（未 push）：machines `838bb0e8`（ring 排队）、`98efa6bd`（v24 shader）、
  `045fb95c`（否定项文档）；主仓 `8aed96dc9`、`16da7c374`。
- 未提交：本轮内存布局改动、本报表、优化记录文档。
  `kernel/make.bsp` 里混有并行会话的 `cpu_sleep.o` 位置调整，提交时需分离。