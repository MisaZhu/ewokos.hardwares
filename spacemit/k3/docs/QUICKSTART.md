# SpacemiT K3 EwokOS Quickstart Guide

> Language: **English** | [中文](QUICKSTART.zh.md)

This guide explains how to build EwokOS for **SpacemiT K3** (8× X100 host/scheduler cores + 8× A100 AI compute cores with RVV 1.0 VLEN=1024, IME2 matrix extension, and 8×384 KiB TCM), compile CUDA kernels to RV64GCV/IME2 with `kudacc`, run boardless verification under QEMU, and run on-board operator tests and GGUF LLM inference.

---

## 1. Prerequisites

### 1.1 Target Hardware

- Any SpacemiT K3 board:
  - 8 × X100 (harts 0..7, RV64 RVA23, VLEN=256): EwokOS kernel and KUDA runtime scheduler
  - 8 × A100 (harts 8..15, RV64 RVA23*, VLEN=1024 + IME2 + 8×384 KiB TCM): AI kernel execution
- Serial console (115200 8N1); Ethernet connection if deploying artifacts or models over the network

### 1.2 Host Toolchain

Ensure the following tools are available in `PATH` on your development host (Linux or macOS):

```bash
# Required
riscv64-unknown-linux-gnu-gcc --version   # EwokOS kernel and userspace cross-compiler
clang --version                           # kudacc-rv RV64GCV/Zvfh/IME2 backend (Clang 18+ recommended)
python3 --version                         # Build helpers and pass-hit CI checks

# Optional (for boardless RV64+RVV operator regression on the host)
qemu-riscv64 --version                    # QEMU 8.2+ recommended (rva23s64 / vlen=1024)
```

### 1.3 Source Layout

Assuming the top-level EwokOS checkout is at `<EWOKOS_ROOT>`:

```text
<EWOKOS_ROOT>/
├── kernel/                       # EwokOS RV64 kernel (16-core HMP + RVV context switch)
├── system/                       # Base EwokOS userspace (libc, drivers, shell)
├── hardwares/spacemit/k3/        # K3 BSP (FDT TCM discovery, libk3ai, libkudabsp, k3_rvk_check)
└── projects/
    ├── kuda/                     # KUDA core layer and unified .cu operator library
    ├── kudacc/                   # CUDA -> RV64GCV / SpacemiT IME2 compiler
    └── llm/                      # GGUF LLM inference engine
```

---

## 2. Build Kernel, Userspace, KUDA and LLM

Run all commands below from `<EWOKOS_ROOT>`:

### 2.1 Build the K3 Kernel

```bash
make -C hardwares/spacemit/k3/kernel
```

Outputs: `hardwares/spacemit/k3/kernel/kernel7.img` and `kernel7.elf`. At boot, the kernel discovers the A100 TCM physical window from the board FDT and exports it to userspace via `k3_platform_data_t`.

### 2.2 Build Userspace, KUDA Tests and `llm`

```bash
# 1. Build K3 userspace rootfs (includes libk3ai, libkuda, libkudabsp)
make -C hardwares/spacemit/k3/system

# 2. Build KUDA on-board verification and benchmark binaries (including k3_rvk_check)
make -C hardwares/spacemit/k3/system/libs/kuda test

# 3. Build the GGUF LLM inference binary
make -C projects/llm/bin/llm HW=k3 ARCH=riscv

# 4. Optional: pack an ext3 rootfs image (override MKE2FS / E2FSCK if needed)
hardwares/spacemit/k3/tools/pack_rootfs.sh
```

Key build outputs under `system/build_riscv/k3/`:
- Libraries: `lib/libk3ai.a`, `lib/libkuda.a`, `lib/libkudabsp.a`
- Verification binary: `rootfs/bin/k3_rvk_check`
- Inference binary: `projects/llm/bin/llm/build/llm` (can be installed into target rootfs `/bin/llm`)

---

## 3. Compile CUDA Kernels to RISC-V with `kudacc`

### 3.1 Build the Host Compiler

```bash
make -C projects/kudacc all
```

This builds `projects/kudacc/bin/kudacc` (driver, CUDA frontend, and C/RVV codegen) and `projects/kudacc/bin/kudacc-rv` (RV64 PIC compiler/linker and `.rvk` packer).

### 3.2 Compile `.cu` Sources into `.kfatbin`

Targeting SpacemiT K3 (VLEN=1024, Zvfh, Zicbop, and IME2 quantized matrix acceleration):

```bash
./projects/kudacc/bin/kudacc \
    --target spacemit.k3 \
    -o ops_rv.kfatbin \
    projects/kuda/scripts/ops_all.cu
```

Common flags:

| Flag | Description |
| --- | --- |
| `--target spacemit.k3` | SpacemiT K3 A100 target (VLEN=1024 + Zicbop + IME2 lowering) |
| `--target riscv64` | Standard RV64GCV (zero vendor-specific instructions; portable to any RVV 1.0 CPU or QEMU) |
| `--strict-fp32` | Strict IEEE-754 FP32 libm math path (disables fast-math approximations) |
| `--trace-passes` | Print per-kernel optimization pass hits (`grid_unroll_jam` / `IME2` / `SPMD`) and rejection reasons |
| `-o <file>.rvk --rvk` | Emit a single-architecture `.rvk` PIC image directly |

You can also build `k3_rvk_check` together with `rootfs/lib/kuda/ops_rv.kfatbin` via the K3 KUDA Makefile:

```bash
make -C hardwares/spacemit/k3/system/libs/kuda rvk
```

### 3.3 Boardless Host & QEMU Regression

Run frontend unit tests, pass-hit/soundness CI assertions, and full RV64+RVV QEMU verification on the host without physical hardware:

```bash
# Frontend, scope, GLSL, pack unit tests + pass-hit & soundness CI checks
make -C projects/kudacc test check-passes

# Full QEMU operator verification (built-in + custom CUDA kernels, VLEN=1024 & VLEN=256)
make -C projects/kudacc check-rv
```

---

## 4. Deployment and Target Boot

Deploy the kernel image and rootfs (or binaries, `ops_rv.kfatbin`, and GGUF model files) to the target board. Exact boot/flashing steps (SD/eMMC, TFTP/PXE, or Type-C fastboot) depend on your board firmware; see [K3 Hardware Debug Flow](K3_HW_DEBUG_FLOW.md) for a reference flow.

### 4.1 Optional: Network NFS Mount and SSH Access

For iterative development with large GGUF models, you can bring up networking, mount an NFS export, and start `sshd` from the EwokOS serial shell:

```sh
# Configure IP and inspect Ethernet status
/bin/ipconfig
/bin/devcmd /dev/eth0 status

# Mount a remote NFS export (substitute your server IP, export path, and mount point)
/bin/ipcserv /drivers/nfsfsd <MOUNT_DIR> <NFS_SERVER_IP>:<NFS_EXPORT>

# Start SSH daemon if not already running at boot
/bin/bgrun /sbin/sshd <SSH_PORT>
```

Then connect from your host via `ssh -p <SSH_PORT> <USER>@<BOARD_IP>`.

---

## 5. On-Board Operator Verification and LLM Inference

In the commands below, substitute `<BIN_DIR>` (e.g. `/bin` or your mount directory), `<FATBIN_DIR>` (e.g. `/lib/kuda` or your mount directory), and `<MODEL_PATH>` with your actual paths on the board.

### 5.1 Run `k3_rvk_check`

```sh
# Verify built-in operators (defaults to /lib/kuda/ops_rv.kfatbin if no path is passed)
<BIN_DIR>/k3_rvk_check <FATBIN_DIR>/ops_rv.kfatbin

# Also verify custom CUDA kernels (pass custom_rv.kfatbin as argv[2])
<BIN_DIR>/k3_rvk_check <FATBIN_DIR>/ops_rv.kfatbin <FATBIN_DIR>/custom_rv.kfatbin

# Pure compiled mode (disable hand-written quant fast-paths; run 100% kudacc output)
export K3_RVK_FAST_QUANT=0
<BIN_DIR>/k3_rvk_check <FATBIN_DIR>/ops_rv.kfatbin <FATBIN_DIR>/custom_rv.kfatbin
```

A successful run reports per-operator numerical error checks and 8× A100 microbenchmark results, ending with `K3_RVK_CHECK_ALL_PASSED`.

### 5.2 Run GGUF LLM Inference

```sh
# One-shot text generation (replace <MODEL_PATH> with a GGUF model on the board)
<BIN_DIR>/llm --gen <MODEL_PATH> \
    --cubin <FATBIN_DIR>/ops_rv.kfatbin \
    --prompt "Explain RISC-V vector extension in two sentences." \
    --tokens 64 --temp 0

# Prefill / decode throughput benchmark
<BIN_DIR>/llm --bench <MODEL_PATH> \
    --cubin <FATBIN_DIR>/ops_rv.kfatbin \
    --pp 64 --tg 32
```

To force all operators through `kudacc`-compiled RVK kernels during LLM execution, set `export K3_KUDA_FORCE_COMPILED=1` before running `llm`.

### 5.3 Runtime Environment Variables

| Variable | Default | Description |
| --- | --- | --- |
| `K3_KUDA_THREADS` | `8` | Number of A100 worker threads (pinned to harts 8..15) |
| `K3_KUDA_FORCE_COMPILED` | `0` | Set to `1` to force all kernels onto `kudacc`-compiled RVK code (`k3_rvk_check` enables this automatically) |
| `K3_RVK_FAST_QUANT` | `1` | `1` enables fast-path quant dispatch; `0` forces quantized ops through compiled RVK code |
| `K3_RVK_TCM` | `1` | Set to `0` to bypass A100 TCM and allocate in DRAM (for A/B debugging) |
| `K3_RVK_TILE_MAX_MB` | `256` | Memory budget (MiB) for the IME2 weight tile cache |

---

## 6. Troubleshooting

1. **EwokOS shell quoting**
   The built-in EwokOS shell does not strip single quotes `'...'`. Always use double quotes `"..."` for `--prompt` strings containing spaces.
2. **NFS directory caching when overwriting files**
   When using `nfsfsd`, overwriting an existing binary or `.kfatbin` in place may leave cached directory entries or file sizes on the board. Place updated files in a fresh subdirectory or remount the NFS path.
3. **ABI v5 (`hw_caps`) synchronization**
   `.kfatbin` images compiled with current `kudacc` probe IME2 support via `rvk_rt_ctx.hw_caps` (ABI v5) and should be paired with a matching `libkudabsp`. Pairing a newer `.kfatbin` with an older `libkudabsp` safely falls back to standard RVV without crashing, but will not engage IME2 acceleration.
4. **Checking optimization pass hits for custom CUDA kernels**
   Pass `--trace-passes` during host compilation to inspect which optimization pass matched each kernel and why any kernel fell back:
   ```bash
   ./projects/kudacc/bin/kudacc --target spacemit.k3 --trace-passes -o test.kfatbin my_kernel.cu
   ```
