# A210 KUDA CPU backend

TOQR binds a versioned module to native operators. Its first vector route
accepts contiguous FP32 `vec_add(a, b, out, n)` and invokes SHL's RVV add.
The Llama module uses KUDA's portable C kernels for the remaining operations,
including the Q4_K and Q6_K matrix-vector products. The two benchmark modules
differ only in how they execute the residual additions.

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
bounds. The second runs the upstream synthetic two-layer quantized Llama
through both routes and checks all 256 logits at three positions against the
double-precision reference (absolute tolerance 0.002) and against each other
(exact). The scalar counter must stay zero and the vector counter must advance.
Expected final lines:

```text
TOQR_SHL_RVV_OK vec_add count=259 launches=2
TOQR_LLAMA_FIXTURE_OK positions=3 vocab=256
```

## Article-model benchmark

The planned physical-board workload uses Llama-3.2-1B-Instruct Q4_K_M, the
English sky prompt in the Orin benchmark, greedy generation, context 512 and
96 generated tokens with EOS ignored. The runner requests LLM_PB=8; libllm
uses the paths supported by the module. The 32 MiB embedded boot filesystem
and the initial 128 MiB low-DDR allocation window cannot host this workload.
A board-accessible model file and sufficient mapped DDR are prerequisites.

With those available, run `/bin/toqr-bench /path/to/model.gguf scalar` and
`/bin/toqr-bench /path/to/model.gguf rvv` on the same board. Record the
model SHA-256, clock settings and image revision. Warm up both modes, then
alternate their order for five measured pairs. Match TOQR_IDS across all
runs, require SHL launches only in the RVV mode, and report the median
prefill and decode tokens/s separately. Decode throughput uses timed decode
steps because prefill produces the first generated token. Compare against
Orin only as a separate device and software configuration.
