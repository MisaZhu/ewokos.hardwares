# A210 KUDA CPU backend

TOQR binds a versioned module to native operators. The `llama-rvv.toqr`
module uses SHL's RVV add for FP32 residual additions and supplies native
RVV implementations of `q4k_gemv` and `q6k_gemv`. Both GEMV kernels read
the original GGUF blocks, unpack the quantized values and accumulate the
FP32 dot products in vector registers. They use RVV 1.0 and decode FP16
scales through the shared KUDA helper. Prefill uses a GEMV per input vector.
Other operators use the portable C kernels in both modes.

## Build the board image

Run from the EwokOS checkout containing the accompanying RV64 context support
and this hardware revision. Use Python 3, a host C compiler, an RV64 bare-metal
compiler with RVV 1.0 intrinsics (the `__riscv_` names), binutils and mke2fs.

```sh
git submodule update --init projects hardwares
git clone https://github.com/XUANTIE-RV/csi-nn2.git ../csi-nn2
git -C ../csi-nn2 checkout a3ffe0a7b359c82f272300fbdb5fa384bdf45a61
make -C hardwares/zhihe/a210/system rootfs TOQR_SHL_DIR="$PWD/../csi-nn2"
make -C hardwares/zhihe/a210/kernel ROOTFS="$PWD/system/build_riscv/a210/rootfs.ext2"
```

The image is `hardwares/zhihe/a210/kernel/a210-ewokos.img`. Boot it from
RAM with the DTB and UART4 settings already used on the board. At the
serial login prompt enter `guest`, then run the following commands.

```sh
/bin/toqr-check
/bin/toqr-bench --check
```

The first checks 259 sums, the vector tail, changed input values and buffer
bounds. The second checks Q4_K and Q6_K GEMV against scalar KUDA and a
double-precision dot product over GGUF-dequantized values, including odd
row counts, unaligned weight addresses and short buffers. It then runs the
two-layer quantized Llama at three positions, comparing all 256 logits per
position against the double-precision reference and between modes with an
absolute tolerance of 0.002. The scalar dispatch counters stay at zero.
The RVV mode must issue SHL add and both quantized GEMV launches.

```text
TOQR_SHL_RVV_OK vec_add count=259 launches=2
TOQR_QUANT_GEMV_OK formats=2 cases=4 rows=17
TOQR_LLAMA_FIXTURE_OK positions=3 vocab=256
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
make -C hardwares/zhihe/a210/system rootfs model-rootfs \
    TOQR_SHL_DIR="$PWD/../csi-nn2" \
    TOQR_MODEL="/absolute/path/Llama-3.2-1B-Instruct-Q4_K_M.gguf"
make -C hardwares/zhihe/a210/kernel ROOTFS="$PWD/system/build_riscv/a210/rootfs.ext2"
```

Put `a210-ewokos.img`, `system/build_riscv/a210/toqr-model.ext2` and the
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
tftpboot 0xc8000000 toqr-model.ext2
setenv toqr_rdsize ${filesize}
setenv fdt_high 0xffffffffffffffff
setenv initrd_high 0xffffffffffffffff
booti 0x80200000 0xc8000000:${toqr_rdsize} 0xc7e00000
```

Check that each load finishes successfully. The environment changes above are
temporary. The board BSP validates the supplied handoff against DRAM and the
reserved-memory ranges in the DTB. It keeps the firmware, DTB and ramdisk
out of the allocator. Look for `a210: model bootfs` followed by the
`guest` login.

## Compare the two model runs

Begin with two generated tokens to check the model load, prompt processing,
and decoding. The default generated-token count for the article workload
is 96, with EOS ignored, using the same English sky prompt, greedy
sampling and a 512-token context.

```sh
/bin/toqr-bench /models/model.gguf scalar 2
/bin/toqr-bench /models/model.gguf rvv 2

/bin/toqr-bench /models/model.gguf scalar
/bin/toqr-bench /models/model.gguf rvv
```

Save the serial log, including the `TOQR_IDS` and `TOQR_BENCH` lines.
Compare the token IDs across both arms. On this GGUF, the RVV run should
report nonzero `shl_launches`, `q4k_rvv_launches` and `q6k_rvv_launches`,
and the scalar run should report zeros. Report any token differences with
the throughput, since vector accumulation changes the rounding order.
Alternate the order of the arms after a warm-up, record board clock
settings, and report median prefill and decode tokens/s over five pairs.
Decode throughput uses timed decode steps because prefill produces the
first generated token. Compare any Orin results as a separate hardware
and software configuration.
