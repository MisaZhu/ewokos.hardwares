# Q8B 三模型 profile 与 decode 性能汇总

板：Radxa Dragon Q8B（SC8280XP / Adreno 690），EwokOS PXE（rootfs=self）。
模型：Llama-3.2-1B-Instruct Q4_K_M（807MB）、Qwen3-4B-Instruct-2507 Q4_K_M（2.5GB）、
Gemma4-E4B-it Q4_K_M（4,977,171,584 B，666 tensors）。
代码：projects `e7e31ecf` / machines `98becece` / 主仓 `f89f7448d`（含上游合并，已 push）。
Gemma 最优档 = `LLM_Q4F=2`（上传期 Q4_K 收缩，opt-in，默认关）+ prefill 分批包 P。

## 0. 带宽参照与口径

| 参照 | GB/s | 说明 |
|---|---:|---|
| vec_add 实测（2读1写） | 55.5–55.8 | BIOS DDR 使能 2092 MHz 后实测；改前 46.95–46.98 |
| 只读流实测（vec4 f32 / ple gemv） | 58.7–60.2 | 只读核的分母应取此值 |
| 固件使能 2092 MHz 换算 | 66.9 | 2092×2×16B |
| 规格 LPDDR4X-4266×128bit | 68.3 | 理论峰值 |

- SBL 打印 `DDR Frequency, 1555 MHz` **不是最终运行频率**（使能 1708→2092 后打印不变而 vec_add +18.3%）。
- `--prof` 口径每 launch 同步，总速率比正常低约 7–25%（模型相关），**分项只取 prof、总速率取正常轮**。
- 下表 decode 均为正常轮实测（贪心 temp 0，ctx512，同加载 off/k3）；prof 表单独标注。
- 2026-12-03 合并后回归：selftest 865/17 过；模型轮因主机 USB 网卡掉线停滞，**合并栈的模型级复测待链路恢复补跑**。

## 1. 每 token 权重流量（gguf 张量表精算，offset+size=文件大小交叉验证）

| 模型 | MB/token | 备注 |
|---|---:|---|
| Llama-3.2-1B | 799.9 | tied lm_head Q6_K 215.5MB 占 27% |
| Qwen3-4B | ~2260 | head Q6_K 320MB 占 14% |
| Gemma4-E4B 原始 | 3023.5 | PLE 大表 1.94GB 按行查不计；ple_proj BF16→F32 计 110MB |
| Gemma4 Q4F=1 | 2740.0 | inp_gate/proj/ple_proj F32→Q4_K（−283.5） |
| Gemma4 Q4F=2 | 2590.6 | 再 Q6_K down/v→Q4_K（−149.4） |

流式上限（÷55.6 GB/s）：Llama 14.4ms→69.4 tok/s；Qwen 40.6ms→24.6；Gemma Q4F2 46.6ms→21.4。

## 2. decode / prefill 总表（新 BIOS 实测，最终代码）

| 模型 | 负载 | off tok/s | k3 tok/s | k3 命中 | prefill |
|---|---|---:|---:|---:|---:|
| Llama | 散文96 sky-blue | 54.69 | 55.22 | 3/7 | 331 ms |
| Llama | 复述×5 64 | 54.87 | 87.50 | 33/35 | 358 ms |
| Qwen | 散文96 | 17.16 | 17.44 | 3/5 | 1101 ms |
| Qwen | 复述×5 64 | 17.27 | 27.01 | 32/36 | 1200 ms |
| Gemma Q4F2 | 散文96 | 14.18 | 14.05 | 0/4 | 790 ms |
| Gemma Q4F2 | 复述×5 64 | 14.29 | 24.42 | 34/41 | 721 ms |

- Gemma 散文 k3≈off：门控 lookup 触发少，不负收益；复述端 k3/off=1.70×（三模型最高）。
- Gemma prefill 721ms 为 P 包后（P 前 920ms）；散文 prefill 790ms 为 P 前测（P 只改 prefill 组织，decode 与文本不变已证）。
- 六轮 dialog（ctx14→583，Gemma K-off）：off 逐轮 decode 7511–9711ms；P 后 pass0 墙钟 142→115s；命中率 77.9%（95/122），off/on 文本一致。
- ctx2048：Gemma 原 OOM；Q4F=1 下装载+生成已测（off 12.81 / k3 21.40）；Q4F=2 设备 4.24GiB 更小，未单测。

## 3. 带宽利用率（off，分母明示）

| 模型 | 有效 GB/s | /vec_add 55.6 | /只读 60 |
|---|---:|---:|---:|
| Llama | 43.9 | 79% | 73% |
| Qwen | 39.0 | 70% | 65% |
| Gemma Q4F2 | 37.0 | 66.5% | 61.7% |

k3 的总线利用率按实际搬移字节算更低（Gemma 30.1 GB/s），但每产出 token 流量摊薄 2.13×，故 tok/s 反超——投机赚流量摊薄而非总线效率。

## 4. Gemma4 prof 分项（Q4F=2，prof-sync 口径，88 步=24 prefill+64 decode）

| 类别 | calls | 总 ms | µs/call | GB/s | ms/token |
|---|---:|---:|---:|---:|---:|
| gemv q4k | 23636 | 3906.4 | 165.27 | 37.29 | 44.4 |
| gemv q6k | 2432 | 969.8 | 398.78 | 36.32 | 11.0 |
| lm_head | 256 | 526.1 | 2054.92 | 45.92 | 6.0 |
| rmsnorm | 19760 | 823.9 | 41.69 | — | 9.4 |
| attention | 3192 | 280.0 | 87.72 | — | 3.2 |
| add/mul/silu | 7140 | 131.9 | 18.48 | — | 1.5 |
| rope | 5016 | 81.7 | 16.29 | — | 0.9 |
| emb row | 176 | 3.5 | 20.11 | — | 0.04 |
| argmax | 127 | 8.8 | 69.05 | — | 0.1 |
| emit | 63 | 28.5 | 453.14 | — | 0.3 |

正常轮 off 70.0ms/token；prof 合计 76.8ms/token（同步税）。差距分解：42 层小算子 ~15ms（延迟受限）+ GEMV 对只读参照 ~8ms（dequant 依赖链）。

历史对照（Gemma K-off，opt6/opt7 prof）：emb row 曾 2248µs/call（大段每次 launch attach）→ 行拷贝后 17.9–20.1µs；q4k 36.47→39.58 GB/s（R8S1 分派）；head 40.42→46.94。

## 5. Llama / Qwen prof 分项（**旧 BIOS 历史口径**，v23/v30 期；新 BIOS 仅总速率实测）

Llama（19.7ms/step 旧 BIOS）：GEMV 18.15 + 小算子 1.53；每 launch 固定 ~7µs ×73；
step2/step3 分项：Q4_K 12.11→15.21ms（1.26×）、Q6_K 3.20→3.77、lm_head 4.74→6.09（1.29×）。
Qwen（64ms/token 旧 BIOS）：2.26GB ÷42GB/s ≈54ms + 开销；step2 比值未单测（历史遗留）。
**待补**：链路恢复后对 llama/qwen 各跑一轮 `offp` 取新 BIOS 分项，替换本节历史值。

## 6. 核级 bench（干净口径，cap1024，新 BIOS）

| 核/形状 | ms/iter | GB/s |
|---|---:|---:|
| vec_add 4M | 0.904 | 55.6 |
| gemv f32 vec4 4096×2048 | 0.571 | 58.9 |
| gemv f32 vec4 10752×2560 (ple) | 1.833 | 60.1 |
| gemv f32 vec4 256×2560 (igate) | 0.060 | 44.1 |
| q4k R8S1 10240×2560 (gate) | 0.312 | 47.2 |
| q4k R4S2 2560×10240 (down) | 0.340 | 43.4 |
| q4k R8S1 32768×2048 | 0.757 | 49.9 |
| q6k R4S4 2560×10240 | 0.526 | 40.9 |
| q6k lm_head 128256×2048 | 4.412 | 48.9 |

（GB/s 由形状字节÷ms 复核：Q4_K 144B/256、Q6_K 210B/256、F32 4B；与 bench 打印一致。）

## 7. 正确性与回归

- selftest 865/17（16 既有 batch==incr 容差 + 1 量化近并列 argmax），**须关 LLM_Q4F**（旋钮会量化合成模型）。
- 新核均对独立 double 参考对拍；Q4_K 量化器对上游 quantize_row_q4_K_ref 真实张量 0.05–0.06% 字节差。
- 三模型各轮 id 逐位一致；Gemma 复述文本与上游 llama.cpp 逐字一致；Q4F 散文与上游 F32 贪心分歧但连贯同义（已批代价）。
- 合并后 selftest 865/17 过；模型级复测待链路恢复。

## 8. 横向定位

Android W4 CPU（NEON/i8mm）最好档 decode 7.62–7.80 / prefill 20.1–20.7 tok/s：
Q8B Gemma off 14.29 = 1.8–1.9×，k3 24.42 = 3.1×，prefill ~33（24tok/721ms）≈1.6×。

## 9. 剩余空间

- off 利用率 66.5–79%；差距在小算子延迟与 dequant 依赖链，R/S、FP16、x 暂存、布局打包、融合净收益均已实测否定或中性（见投机文档否定项表）。
- 大幅提升只剩：草稿模型（摊薄流量，未批）、更激进量化（质量代价递增）。