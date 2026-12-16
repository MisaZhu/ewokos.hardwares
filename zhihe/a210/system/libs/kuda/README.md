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
| GQA | RVV dot products and value accumulation, with TORQ-Tile vector exponential for softmax |
| RMSNorm, RoPE and Q4_K/Q6_K embedding lookup | RVV kernels for libllm's tensor layouts |

The build compiles the needed TORQ-Tile sources at the pinned revision
below. The original GGUF weights stay compressed in memory. For GEMV,
TORQ converts a tile at a time to TORQ-Tile's layout and dynamically
quantizes activations to INT8 per 256 values. It accumulates the output
in FP32. Prefill calls GEMV for each input vector. The Llama module
has no portable C dispatch fallback. The executables report no compute
device if RVV is unavailable.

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
```

The first command checks 259 TORQ-Tile vector adds, including the tail
and rejection of a short buffer. The graph test checks dependencies,
replay, parameter changes and stream capture. The benchmark checks both GEMV formats
against GGUF dequantization and an independent double-precision dot
product using independently reconstructed INT8 activations. It then
checks sampled logits and the top token at three positions of a
two-layer Llama fixture against an independent INT8-activation
reference. It also checks the RVV dispatch counts.

```text
TORQ_VEC_ADD_OK vec_add count=259 launches=2
TORQ_GRAPH_OK
TORQ_QUANT_GEMV_OK formats=2 cases=4 rows=17
TORQ_LLAMA_FIXTURE_OK positions=3 vocab=256
```

## Boot the article-model workload from RAM

Use the 4 GiB A210 EVB layout. The separate, read-only ext2 filesystem
carries both the boot files and the GGUF. An Image booted without a ramdisk
still uses the embedded filesystem and the original 128 MiB RAM limit.

Download the [Llama-3.2-1B-Instruct Q4_K_M GGUF](https://huggingface.co/bartowski/Llama-3.2-1B-Instruct-GGUF/blob/main/Llama-3.2-1B-Instruct-Q4_K_M.gguf)
or the [ModelScope mirror](https://www.modelscope.cn/models/bartowski/Llama-3.2-1B-Instruct-GGUF/files),
and check SHA-256 `6f85a640a97cf2bf5b8e764087b1e83da0fdb51d7c9fab7d0fece9385611df83`.
The SDK requires Python 3.8 or later for `model-rootfs`. From the EwokOS root:

```sh
make -C hardwares/zhihe/a210/system rootfs model-rootfs TORQ_AUTO_FETCH=1 \
    TORQ_MODEL="/absolute/path/Llama-3.2-1B-Instruct-Q4_K_M.gguf"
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

## Measure Llama-3.2-1B on A210

Begin with two generated tokens to check model load, prefill and decode.
The default run generates 96 tokens with EOS ignored, greedy sampling,
a 512-token context and the article's English sky prompt.

```sh
/bin/a210-rvv-bench /models/model.gguf torq-tile 2
/bin/a210-rvv-bench /models/model.gguf torq-tile
```

Save the `TORQ_IDS` and `TORQ_BENCH` lines. The latter reports separate
prefill and decode tokens/s. `tile_launches`, `q4k_rvv_launches` and
`q6k_rvv_launches` should all be positive for this GGUF. Dynamic INT8
activation quantization can change logits and generated tokens. Record
the tokens alongside throughput, and record the board clocks and
toolchain version. For a timing comparison, use the same GGUF, prompt
and token count. After warm-up, take the median over five runs. Decode
throughput uses timed decode steps since prefill produces the first
generated token.
