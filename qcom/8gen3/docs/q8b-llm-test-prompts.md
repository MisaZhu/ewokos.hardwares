# Q8B LLM 测试提示词与协议文档

配套：`q8b-llm-three-model-performance.md`（成绩）、`q8b-speculative-decoding-optimization.md`（投机）。
所有提示词逐字收录，供复跑与跨平台（jetson/助手）对照。**改一个字即不可与历史数据比。**

## 1. 提示词清单（逐字）

| # | 提示词 | tokens | ctx | 用途 / 预期 |
|---|---|---:|---:|---|
| P1 | `Explain in one paragraph why the sky appears blue during the day.` | 96 | 512 | 自由散文端。lookup 触发少（3–7 草稿/96tok），k3≈off 为正常；**不得期望投机正收益** |
| P2 | `Repeat this sentence five times: The quick brown fox jumps over the lazy dog.` | 64 | 512 | 复述端（lookup 有利端）。预期输出=该句×5；三模型命中 83–94%，k3 1.56–1.70× |
| P3 | `Write a short story about a robot who learns to garden.` | 96 | 512 | Gemma 早期散文基线（10.36 旧 BIOS）；与 P1 不可互比 |
| P4 | `List the numbers from 1 to 60, separated by commas.` | 64 | 512 | **Gemma 病态提示**：数字位拆分 tokenizer 使后缀匹配系统性错（0/16 接受）。只用于演示该病态，**不得用作投机收益判据** |
| P5 | `Count from 1 to 30 separated by commas.` | 16 | 2048 | 固定自检用例（配 `--prof`）：21 prompt+16 gen；Llama 历史基线锚点 |
| D1–D6 | 见 §2 dialog | 96/轮 | 1024 | 长上下文多轮；末轮触发跨轮 lookup（89.7% 命中） |

P2 预期输出逐字（Gemma，--ignore-eos 下尾部特殊 token 另计）：
```
The quick brown fox jumps over the lazy dog.
The quick brown fox jumps over the lazy dog.
The quick brown fox jumps over the lazy dog.
The quick brown fox jumps over the lazy dog.
The quick brown fox jumps over the lazy dog.
```

## 2. dialog 六轮（`--dialog <model> @/mnt/nfs/dialog.txt`，轮间 `||`）

```
What is Rayleigh scattering?||How does it explain the blue sky?||Why is the sunset red instead?||Summarize our discussion in two sentences.||List the three key terms we used, numbered.||Repeat your earlier summary exactly.
```

- 逐轮累积历史、每轮重 prefill（ctx 14→128→241→355→471→583）。
- off/on 两遍文本须逐字一致；报每轮命中率与总命中率（Gemma 基线 77.9%=95/122）。
- 文件走 NFS（rd 单行 ~194 字符上限，334 字符的 inline turns 会被板端 shell 静默跳过）。

## 3. 合成模型 / 无 tokenizer 用例

- `llm --synth <path>`：尺寸取 `SYN_E/L/KV/HD/FF/V/CTX`；**syn_write 成功返回 1**（别当退出码）。
- `llm --gen-ids <model> 5,6,7,5,6,7,5,6,7,5,6,7 <max>`：重复 id 提示，40MB 合成模型端到端投机机制验证（100% 接受是输出收敛所致，**不得外推真实模型**）。
- 拒绝路径：`LLM_SPEC_AB` 数字轮（每第 N 个草稿故意错）覆盖 0/50/75/100% 接受。

## 4. 环境旋钮矩阵

| 旋钮 | 值 | 作用 | 协议约束 |
|---|---|---|---|
| `LLM_SPEC_AB` | `off,lk2,lk3[,0,4,2,1][,offp]` | 同加载多轮对比；首轮必须 off（录 id） | 数字轮=replay 机制上限，**与真实 lk 轮分开报** |
| `LLM_SPEC_K` | 1/2 | 两/三 token 验证 | selftest 的 triple 检查需 =2；**总数随检查项变，判回归比失败集合** |
| `LLM_Q4F` | 1/2 | Gemma 上传期 Q4_K 收缩 | **selftest 必须关**（会量化合成模型）；真实轮才开 |
| `KUDA_Q8B_POOL` | 1 | 强制 64MiB 池 | Gemma 小合成模型需要；真模型首张嵌入自然建池 |
| `KUDA_GEMV_WARPS` | 128/1024 | bench warp cap | A/B 两侧必须同 cap；llm 默认 1024 |
| `KUDA_BENCH_FILTER` | 子串 | bench 过滤 | 非 `op_` 值会跳过小算子 bench；`g2_`/`g3_`/`gnc_`/`scan` 各有取数口径 |
| `--prof` | — | 每 launch 同步分项 | 总速率比正常低 7–25%，**只取分项不取总速率** |

## 5. rd profile 模板与硬约束

```
@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/ramfsd            /tmp
@/bin/ipcserv /drivers/8gen3/uartd        /dev/tty0
@set_stdio /dev/tty0
@export ADRENO_ENABLE=1
@/bin/ipcserv /drivers/8gen3/g2dd        /dev/g2d
@/bin/ipcserv /drivers/8gen3/net         /dev/eth0
@/bin/ipcserv /drivers/netd              /dev/net0 /dev/eth0
@/bin/sleep 5
@/bin/devcmd /dev/net0 ip
@/bin/ipcserv /drivers/nfsfsd /mnt/nfs 192.168.8.1:/Users/tony/work/nfs-orin
@cd /tmp
@export KUDA_Q8B_POOL=1
@export LLM_SPEC_K=2
@/bin/llm --selftest /lib/kuda/ops.q8b
@export LLM_Q4F=2
@export LLM_SPEC_AB=off,lk3
@/bin/llm --gen /mnt/nfs/g4.gguf --ctx 512 --ignore-eos --tokens 64 --cubin /lib/kuda/ops.q8b --prompt "Repeat this sentence five times: The quick brown fox jumps over the lazy dog."
```

- **单行 ≤194 字符**（194 已验证、334 被静默跳过）；长提示缩短或走 @file；出 profile 后
  `awk '{print length($0)}' x.rd | sort -n | tail -1` 检查。
- selftest 行必须在 `LLM_Q4F` export **之前**。
- 每启动大块分配 ≤3 次；**Gemma 双加载同启动必失败**（1.94GB 重分配碎片化）——旧/新对照分启动。
- 模型短名硬链接 `g4.gguf`（NFS 透明）省行长度。
- 完成判据：串口 `irq enabled` + `login:`；过短 done（~55s）先 grep `no 1179`/`cannot parse`/`alloc failed`。
- 全核一致慢 ~4× = 平台态（selftest 时长快判：健康 15–25s vs 慢 ~100s），数据作废重跑。

## 6. 上游参照命令（llama.cpp，主机）

```
~/work/llama.cpp/build-native/bin/llama-cli -m <model.gguf> -st --temp 0 -n <tokens> \
    --no-display-prompt [--reasoning off] -p "<提示词逐字>"
```

- 该 build **不支持 -cnv**（报 invalid argument）；单轮用 `-st`。
- **散文必须 `--reasoning off`**：gemma3n 内置模板对散文触发 thinking（输出以 [Start thinking] 开头），引擎模板无 thinking，不加则参照不公平；复述不触发。
- 参照存档：/tmp/upstream-repeat.txt、/tmp/upstream-prose.txt。

## 7. 验收判据

1. 同加载各轮 `ids same`；off/on 文本逐字一致（dialog）。
2. selftest 失败集合 = 16 条 batch==incr 容差 + 1 条量化近并列 argmax（865/17，关 Q4F）。
3. 新核/改核须对独立 double 参考对拍（vec_add selftest 或 llm selftest），**不为过测试放宽容差**。
4. 收益报数三口径分离：真实 lookup vs replay、散文 vs 复述、prof vs 正常轮。
5. 融合/批量化类改动须测**净时间**（launch 数下降≠提速；I 与 P1-P3 均中性的教训）。