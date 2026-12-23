# TORQ-Tile acceleration on A210

[**TORQ-Tile**](https://github.com/XUANTIE-RV/torq-tile) is XuanTie's
Apache-2.0 microkernel library for RISC-V. On A210, the same libllm and
KUDA interfaces used by other EwokOS targets can run quantized Llama on
the XuanTie CPU's RVV 1.0 vector unit. TORQ binds the module's operator
name and parameter signature to an RVV implementation.

```text
libllm → kuLaunchKernel → TORQ → TORQ-Tile and RVV operators → A210 CPU
```

| Llama operators | Implementation |
| --- | --- |
| Q4_K and Q6_K projections and logits | TORQ-Tile INT8 × INT4/INT6 RVV microkernels |
| FP32 matrix-vector products, residual add, multiply and SiLU | TORQ-Tile FP32 RVV microkernels |
| GQA | Causal RVV prefill, per-head V blocks shared across queries during decode and TORQ-Tile vector exponential for softmax |
| RMSNorm, RoPE and Q4_K/Q6_K embedding lookup | RVV kernels for libllm's tensor layouts |

After uploading the model, libllm calls `k3_prepack` for fixed weights.
TORQ interleaves Q4_K and Q6_K codes once in the device allocation.
The compressed scales and minima stay alongside the codes. This preserves
the original byte count and leaves the GGUF file unchanged. Reads of a
tied embedding recover just the requested bytes. A write or an incompatible
matrix view restores the allocation's GGUF layout.

For prefill, libllm launches `q4k_gemm` or `q6k_gemm` with contiguous
`X[T,K]`, `W[N,K]` and `Y[T,N]`. TORQ processes up to eight tokens per
panel, including short tails. Each token has its own INT8 scale and sums
per 256 activation values. The panel shares the weight codes and expanded
scales, including Q4_K minima. Single-token GEMV quantizes up to 16 input blocks at a time, then
walks contiguous packed weights within each row group. Each 256-column
block keeps its original FP32 accumulation order. `--no-gemv-stream`
restores the block-first traversal for comparison.

For Q4_K, TORQ consumes two adjacent TORQ-Tile activation panels together
when a batch has five to eight tokens. One full-width RVV weight load
supplies both nibbles to every active row. Each group of 32 products starts
at `-8 * sum(a)` in INT16. Adding the correction back while widening keeps
the original FP32 accumulation order. Compute the corrections and scaled
sums once per activation block and reuse them across all output channels.
The wide kernel uses at most 1 KiB for partial sums. Two to four tokens use
the four-row kernel.

In the default mode, Q4_K scales and minima are stored by group. Adjacent
output channels are 4 bytes apart. Each group load feeds up to eight rows.
On a cache miss the wide path expands the GGUF metadata using RVV once for
the batch. The physical scale layout belongs to the weight allocation,
including when switching modes during self-tests. The fetched sources and
the on-disk GGUF layout stay unchanged.

Q6_K also uses the TORQ-Tile 4×1VL driver. For each 16-weight group,
the RVV loop loads the low nibbles, high bits and FP32 scales once for
two to four rows. It centers the codes at zero, accumulates two sets
of eight products in INT16 and widens to INT32 before combining them.
`--q6-stock` restores the library's
row pairs. `--q6-serial` runs one row at a time within the same GEMM.

Single-token GEMV uses the same TORQ-Tile packed weights. The Q4_K loop
accumulates the even and odd nibbles separately. The Q6_K loop accumulates
the low four and high two bits separately and applies the signed offset
once per group using the activation sum. Each INT16 dot is bounded by
`16 * 127 * 15 = 30480`. Both kernels combine partial results in INT32
and preserve the FP32 accumulation order. With the shared Q6_K mode,
cached scales use [group,channel] order for contiguous access in GEMV
and GEMM. The original modes still accept their row-major scale layout.

The conversion scratch limit is 256 KiB. Suballocations, oversized groups
and scratch allocation failures keep the per-tile RVV packing path.
TORQ caches FP32 scales for whole prepacked matrices in upload order.
Both formats use a 64 MiB base pool per process. A base allocation must
leave at least 32 MiB of reported free RAM. Q6_K matrices that exceed the
base budget, including a late output head, can use a further 96 MiB by
default. `--q4-cache-extra` lets Q4_K share that same 96 MiB. The combined
limit is 160 MiB. Each extra allocation must leave at least 128 MiB free
at upload time. Later model allocations also need memory.

Use `--no-q6-cache-extra` to restrict Q6_K to the base pool. Both pools
require weight prepacking and scale caching. When space is tight or an
allocation fails, uncached tiles expand scales once per panel. Writes
and allocation teardown release the associated scales. Check `extra_bytes`
in `TORQ_Q4` and `TORQ_Q6` separately. Both are included in `scale_bytes`.

The current libllm reserves batch buffers for 128 tokens when both GEMM
operators are available, even at a prefill width of eight. For this 1B
model that adds about 33 MiB independently of the scale cache.

## Build the board image

Run from the EwokOS checkout. Use Python 3.8+, a host C compiler, an RV64 bare-metal
compiler with RVV 1.0 intrinsics (the `__riscv_` names), its C++17 frontend,
binutils and mke2fs. TORQ-Tile builds freestanding without the C++ runtime.

Set `TORQ_AUTO_FETCH=1` to let CMake 3.18+ and Git fetch
[TORQ-Tile v1.0.0](https://github.com/XUANTIE-RV/torq-tile/tree/e3fccdf5464c91ba0e2a59bc29b6b912247a81f2).
Repeat the flag on subsequent builds to reuse the checkout under
`system/build_riscv/a210/torq-tile-fetch/src` offline. The system's
`clean` target removes that cache.

```sh
git submodule update --init projects hardwares
make -C hardwares/zhihe/a210/system rootfs TORQ_AUTO_FETCH=1
make -C hardwares/zhihe/a210/kernel ROOTFS="$PWD/system/build_riscv/a210/rootfs.ext2"
```

For an offline first build, set `TORQ_TILE_DIR=/absolute/path/to/torq-tile`.
The build prefers this directory, then an existing `third_party/torq-tile`
checkout, before trying CMake. With no local source and automatic fetching
disabled (the default), `rootfs` builds the base system without the RVV tools.
The RVV programs disable RISC-V relaxation to keep symbol access independent
of the global pointer at program entry.

The image is `hardwares/zhihe/a210/kernel/a210-ewokos.img`. It includes
`ops.torq` for the vector self-test and `llama-torq-tile.torq` for Llama. Boot it from
RAM with the DTB and UART4 settings already used on the board. At the
serial login prompt enter `guest`, then run the following commands.

```sh
/bin/a210-rvv-check
/bin/a210-rvv-graph
/bin/a210-rvv-bench --check
/bin/a210-rvv-bench --check --no-gemm --no-scale-cache
```

The first command checks 259 TORQ-Tile vector adds, including the tail
and rejection of a short buffer. The graph test checks dependencies,
replay, parameter changes and stream capture. The benchmark checks both GEMV formats
against GGUF dequantization and an independent double-precision dot
product using independently reconstructed INT8 activations. It then
checks sampled logits and the top token at three positions of a
two-layer Llama fixture against an independent INT8-activation
reference. Both commands exercise raw and prepacked GEMM, tails, embedding
reads and cache invalidation. They compare all 768 logits from three
single-token steps against one three-token call. Flags select the fixture's
execution mode. The standalone checks exercise all three Q6_K modes,
including extreme activation and weight codes and partial panels.

```text
TORQ_VEC_ADD_OK vec_add count=259 launches=2
TORQ_GRAPH_OK
TORQ_QUANT_GEMV_OK formats=2 cases=4 rows=17
TORQ_GEMV_COMPARE_OK formats=2 layouts=3 inputs=9
TORQ_Q4_GEMM_OK tokens=2-9 modes=4 layouts=3
TORQ_V_CACHE_OK layers=2 decode_calls=7 write_rows=9 fill_rows=2
TORQ_DECODE_V_OK cases=10 max_error=0
TORQ_GQA_OK cases=7 rows=35 layouts=4
TORQ_LLAMA_FIXTURE_OK positions=3 vocab=256
```

## Boot a GGUF from RAM

Use the 4 GiB A210 EVB layout. The separate, read-only ext2 filesystem
carries both the boot files and the GGUF. An Image booted without a ramdisk
still uses the embedded filesystem and the original 128 MiB RAM limit.

Set `TORQ_MODEL` to a local Qwen3-0.6B Q4_K_M GGUF for the 256+1 test.
Record its SHA-256 digest and use the same file for all runs.

For the original chat workload, use the [Llama-3.2-1B-Instruct Q4_K_M GGUF](https://huggingface.co/bartowski/Llama-3.2-1B-Instruct-GGUF/blob/main/Llama-3.2-1B-Instruct-Q4_K_M.gguf)
or the [ModelScope mirror](https://www.modelscope.cn/models/bartowski/Llama-3.2-1B-Instruct-GGUF/files),
and check SHA-256 `6f85a640a97cf2bf5b8e764087b1e83da0fdb51d7c9fab7d0fece9385611df83`.
The SDK requires Python 3.8 or later for `model-rootfs`. From the EwokOS root:

```sh
export TORQ_MODEL="/absolute/path/Qwen3-0.6B-Q4_K_M.gguf"
make -C hardwares/zhihe/a210/system rootfs model-rootfs TORQ_AUTO_FETCH=1
make -C hardwares/zhihe/a210/kernel ROOTFS="$PWD/system/build_riscv/a210/rootfs.ext2"
```

Put `a210-ewokos.img`, `system/build_riscv/a210/a210-model.ext2` and the
board's matching `a210-evb.dtb` in the TFTP directory. Use UART4 to stop at
U-Boot. Run `bdinfo` first. These addresses assume DDR starts at
`0x80000000` and the whole region from `0xc7e00000` through the end of
the model filesystem is available for the handoff on your firmware. Keep
the firmware's reserved memory ranges intact.

```text
tftpboot 0x80200000 a210-ewokos.img
tftpboot 0xc7e00000 a210-evb.dtb
fdt addr 0xc7e00000
fdt resize 0x10000
tftpboot 0xc8000000 a210-model.ext2
setenv a210_rdsize ${filesize}
setenv fdt_high 0xffffffffffffffff
setenv initrd_high 0xffffffffffffffff
booti 0x80200000 0xc8000000:${a210_rdsize} 0xc7e00000
```

Check that each load finishes successfully. The environment changes above are
temporary. The board BSP validates the supplied handoff against DRAM and the
reserved-memory ranges in the DTB. It keeps the firmware, DTB and ramdisk
out of the allocator. Look for `a210: model bootfs` followed by the
`guest` login.

## Measure Qwen3-0.6B Q4_K_M with 256 prompt tokens and one decode step

The `256+1` mode calls `llm_generate_ids` with IDs 0 through 255 in order.
This avoids the chat template and tokenizer. The first sampled ID comes
from prefill. Generating a second ID times one actual decode step.
Expect `TORQ_CASE workload=pp256-tg1 arch=qwen3`, zero cached prompt
tokens and `prompt=256 gen=2 decode_steps=1`. Use `decode_ms` for that
single step. Repeat each configuration before comparing medians.

```sh
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --no-gemm --no-scale-cache --no-gemv-stream
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --no-scale-cache --no-gemv-stream
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --no-gemv-stream
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1
```

Each run enables one more optimization, starting with prepacked GEMV,
then batched GEMM, cross-call scale reuse and finally contiguous GEMV
reads. Verify identical `TORQ_IDS` and check `TORQ_GEMM` for batched
launches and cache hits. `TORQ_GEMV streamed_tiles` counts weight tiles
visited by the single-token traversal, including the last prompt token.
The Llama matrix counts below apply only to that model.

For a small functional test, the host utility can generate a two-layer
Qwen3 fixture after the RVV build. Use it as the input to `model-rootfs`.

```sh
system/build_riscv/a210/toqr-obj/gen-fixture --qwen3 ./tiny-qwen3.gguf
```

### Compare causal GQA prefill with single-row dispatch

For a multi-token step, libllm looks up the optional KUDA entry
`attention_prefill_gqa_rows`. Its ten arguments match `attention_decode_gqa`.
Pass the first visible prefix length `plen = pos0 + 1`, one 64-thread
block per query head and token, and the layer's KV base pointers. Query
row `t` uses positions `[0, plen + t)`. A module without this entry keeps
the per-token launches. Soft-capped attention and prefixes exceeding
2,048 positions keep the existing dispatch.

For `plen >= 16` and head widths up to 128, TORQ groups up to 16 queries
per KV head. It stages one block of up to 48 positions at a time.

- Transpose the common K prefix to [feature, position]. TORQ-Tile's
  8×3VL FP32 SGEMM computes independent positions in adjacent RVV lanes.
  Each query consumes only its visible entries on the causal diagonal.
- Pack V as [position, feature] for one head. On Qwen3-0.6B, the inner
  value loop stride falls from 4 KiB to 512 bytes. It carries partial
  sums in output order and normalizes once, after the last block.

Each module reuses 32 KiB for scores and up to 32 KiB for queries and one
shared K/V block. K is transposed from the current prefix. V can use a
separate write-through buffer owned by the device allocation.
Short prefill prefixes and wider heads use the four-query path. The final
prompt token and decode keep single-row launches and the original QK
reduction order. They can share contiguous V blocks across query heads.
All paths use TORQ-Tile's RVV exponential.

Compare the previous four-query baseline, the new defaults and a row-wise
reference in the same image. The reference omits the optional GQA entry.

```sh
/bin/a210-rvv-bench --check
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --no-k-transpose --no-v-pack --q6-stock --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --gqa-serial --q6-serial --profile
```

The direct GQA tests compare all four layouts with single-row KUDA launches
(absolute tolerance 2e-5). They check a 248-token prefix with in-place K
and V updates, uneven head widths, block boundaries, 2,048 positions and
future-token isolation. The transposed dot products change FP32 summation
order. Check both `TORQ_IDS` on the same hart before comparing timings.

With eight-token batches, each layer uses 32 batched launches for the
first 255 prompt tokens and one single-row launch for the final token.
`TORQ_CALLS` reports actual launches in `attention`, total token rows in
`attention_rows` and multi-row launches in `attention_batches`.
`TORQ_KV` reports the layout switches. `TORQ_ATTN` splits `attention_ms`
into query staging and key transposition (`k_pack_ms`), dot products and
maxima (`qk_ms`), normalization (`softmax_ms`), value staging (`v_pack_ms`)
and weighted sums (`pv_ms`). The total includes setup and counter overhead.
`k_blocks` and `v_blocks` count multi-row packing only. Single-row packing
has separate counts and contributes to the same `v_pack_ms` and `pv_ms`.
`TORQ_Q6` counts shared panels and rows. Each three- or four-row panel saves
one weight pass relative to the stock pairs. Actual DRAM traffic also
depends on the cache.

Disable multi-row K transposition and V packing independently with
`--no-k-transpose` and `--no-v-pack`. Use `--q6-stock` for the GQA comparison and change only
the Q6_K switch for the projection comparison. Compare median prefill
`attention_ms` and `q6k_ms`. Omit `--profile` for throughput measurements.

### Isolate Q6_K scale reuse and single-token GQA

Keep Q4_K caching fixed. Run the baseline, Q6_K alone, single-row V alone
and both changes on one image. Check the hart and both output IDs first.

```sh
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --no-q6-cache-extra --no-decode-v --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --no-decode-v --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --no-q6-cache-extra --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --profile
```

- `TORQ_Q6_PHASE` reports GEMM, GEMV, scale hits and expansions per phase.
  For decode, expect zero GEMM time. Full coverage gives
  `q6_scale_tiles=0` in `TORQ_CALLS`. Compare `q6k_ms + q6_scale_ms`
  and track `load_ms` separately.
- With 16 to 2,048 visible positions, head width up to 128 and all heads
  active, each query group shares a V block of up to 48 positions. The
  two queries per KV head in Qwen3-0.6B use one vector load for two
  weighted sums. Other shapes can use the original row loop.
  `--no-decode-v` selects that loop for single rows. `--gqa-serial`
  also disables multi-row dispatch.
- `TORQ_KV decode_v` reports the switch. `TORQ_ATTN single_v_calls`
  includes the last prompt token under prefill. `single_v_blocks` counts
  only blocks repacked during the launch. With 28 layers and eight KV
  heads, a 257-position decode uses 28 calls and packs 1,344 blocks with
  `--no-v-cache`, or zero blocks with full V cache coverage.

### Compare decode GEMV and write-through V

The first GQA launch for each layer copies its visible V prefix to a
[head,position,feature] buffer. After that, device writes update affected
rows, including projections, bias additions, host and device copies,
memsets and graph replay. A gap is filled on the next read. The original
token-major KV allocation stays readable. Freeing it releases every
associated view. The buffers are capped at 64 MiB per process and each
allocation must leave 32 MiB free. For 28 layers, 512 positions, eight
KV heads and 128 floats per head the total is 56 MiB. Layers without a
buffer use the existing 48-position scratch blocks.

Keep the same GGUF, hart, frequency and Q4_K cache setting. These commands
run the previous kernels, each change in isolation and all three together.

```sh
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --no-q4-gemv --no-q6-gemv --no-v-cache --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --no-q6-gemv --no-v-cache --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --no-q4-gemv --no-v-cache --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --no-q4-gemv --no-q6-gemv --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --profile
```

- `--no-q4-gemv` and `--no-q6-gemv` select the original single-row
  kernels. The latter also restores the original Q6_K scale layout at
  upload. Weight streaming and the scale budgets stay enabled.
  `fast_tiles` counts tiles in single-token projection launches for each
  format. Compare the decode `gemv_ms` fields and scale misses separately.
- `--no-v-cache` restores per-launch V packing. `TORQ_KV v_cache_bytes`
  measures live buffer payloads. On Qwen3-0.6B with full coverage, expect
  `v_cache_calls=28 v_write_rows=28 v_fill_rows=0` in decode.
- `v_fill_ms` and `v_pack_ms` are inside `attention_ms`. `v_write_ms`
  measures updates after a device write and is outside the projection and
  attention timers. Compare `attention_ms + v_write_ms` per run, check both
  output IDs and remove `--profile` for end-to-end `decode_ms`.

### Isolate Q4_K weight sharing and profile both phases

Use the same image, GGUF, frequency and hart. Check the two output IDs
before comparing times. The following runs test the four-row baseline,
wide GEMM with the original 32-byte scale stride, wide GEMM with contiguous
scales, the optional extra cache and TORQ-Tile's serial row loop, respectively.
Remove `--profile` when measuring throughput.

```sh
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-four --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-strided --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-cache-extra --profile
/bin/a210-rvv-bench /models/model.gguf torq-tile 256+1 --q4-serial --profile
```

- `TORQ_HART` reports the firmware hart ID passed in a0 to the single
  running hart. Rebuild both the kernel and filesystem. An older kernel
  or a multi-hart configuration reports `unknown`.
- `TORQ_Q4` counts shared inner panels and the token rows they cover.
  `saved_passes = panel_rows - panels` counts avoided logical traversals.
  `wide_panels` and `wide_rows` count only the five-to-eight-row subset.
  Actual memory traffic depends on the hardware caches.
- `TORQ_Q4_PHASE` splits `q4k_ms` into `gemm_ms` and `gemv_ms` for each
  phase. `act_ms` is already included and covers activation quantization,
  packing and correction preparation. Decode has zero wide panels.
  Compare `q4k_ms + q4_scale_ms` per run and take the median. Check
  `scale_hits` and `scale_expansions` to distinguish reuse from expansion.
- `--profile` records `TORQ_PHASE` and `TORQ_CALLS` for prefill and decode.
  The first sampled ID marks the boundary, so the final prompt GEMV
  belongs to prefill. `q4k_ms` and `q6k_ms` include activation work and
  exclude scale expansion. `attention_ms` covers the GQA operator.
  Normalization, RoPE and sampling are outside these counters.
- `scale_ms` is the sum of `q4_scale_ms` and `q6_scale_ms` on cache misses
  during inference. A fully cached run can report zero. Use
  `--no-scale-cache` without `--q4-cache-extra` to measure every expansion.
  Cache construction is part of model loading. Counter reads add overhead,
  especially when many tiles miss the cache.

## Measure Llama-3.2-1B on A210

Begin with two generated tokens to check model load, prefill and decode.
The default run generates 96 tokens with EOS ignored, greedy sampling,
a 512-token context and the article's English sky prompt.

```sh
/bin/a210-rvv-bench /models/model.gguf torq-tile 2
/bin/a210-rvv-bench /models/model.gguf torq-tile 96 --no-gemm --no-scale-cache --no-gemv-stream
/bin/a210-rvv-bench /models/model.gguf torq-tile 96 --no-scale-cache --no-gemv-stream
/bin/a210-rvv-bench /models/model.gguf torq-tile 96 --no-gemv-stream
/bin/a210-rvv-bench /models/model.gguf torq-tile 96
```

The four 96-token runs keep weight prepacking enabled. The first uses
one GEMV per token, the second shares scales within each GEMM panel,
the third caches scales across calls, and the fourth streams GEMV weights. For a separate
packing test, `--no-prepack` disables weight prepacking and the persistent
scale cache. Compare `TORQ_IDS` for exact agreement before comparing speed.
Save `TORQ_PACK`, `TORQ_GEMM`, `TORQ_GEMV` and `TORQ_BENCH` from each run.

| `TORQ_PACK` field | Meaning |
| --- | --- |
| `load_ms`, `prepack_us` | Total model load time in ms, including the one-time conversion measured in µs |
| `matrices`, `prepacked_tiles` | Matrices and tiles converted at load time |
| `reused_tiles`, `online_tiles` | Weight tiles read directly and tiles repacked during inference |
| `scratch_bytes` | Largest temporary row group used during conversion |

With the model above, expect 113 matrices and zero online tiles when
prepacking succeeds. In `TORQ_GEMM`, `q4k_gemm` and `q6k_gemm` count
multi-token launches. `scale_bytes` measures the live cache. Each panel
visit either hits that cache (`scale_hits`) or expands a tile's metadata
(`scale_expansions`). `batch_reuses` counts the remaining tokens served
by those visits. The three counts sum to the same number of single-token
tile uses across runs at a fixed vector length.

`TORQ_BENCH` reports separate
prefill and decode tokens/s. `tile_launches`, `q4k_rvv_launches` and
`q6k_rvv_launches` should all be positive for this GGUF. Dynamic INT8
activation quantization can change logits and generated tokens. Record
the tokens alongside throughput, and record the board clocks and
toolchain version. For a timing comparison, use the same GGUF, prompt
and token count. After warm-up, take the median over five runs. Decode
throughput uses timed decode steps since prefill produces the first
generated token.
