# MThreads MTT E300 (M1000 "Changjiang" SoC) EwokOS port

Status: **porting about to start**. This directory will hold the board support
package for an EwokOS port to the MThreads MTT E300 edge-AI compute module,
built around the M1000 ("Changjiang" / 长江) heterogeneous SoC: all-big-core
Arm CPU + full-function MUSA GPU + dual-core NPU + VPU/DPU/ISP/Audio DSP.
Nothing here is implemented yet; the parameters below are preliminary notes
collected from MThreads' published product documentation, to be verified
against the real module, its carrier board, and the open-source BSP once the
port begins.

## Module / SoC parameters (approximate)

| Item | Parameter |
| --- | --- |
| Module | MTT E300, 60 × 82 mm MXM 314-pin, –20 °C to +65 °C, up to 45 W |
| SoC | MThreads M1000 "Changjiang" (长江), CPU + GPU + NPU + VPU + DPU + ISP + Audio DSP |
| CPU | 8 × all-big-core Arm, up to 2.65 GHz per core (exact core IP / ARMv8 vs ARMv9 revision to verify) |
| GPU | Full-function MUSA-architecture GPU with Tensor Cores: 12 TFLOPS FP16 / 24 TOPS INT8 @ 1.5 GHz, 3 TFLOPS FP32 |
| NPU | 2 × programmable cores, 13.6 TOPS INT8 each @ 1.5 GHz (MTNN model format, MTC offline compiler) |
| AI compute (fused) | 50 TOPS INT8 dense / 12 TFLOPS FP16 / 3 TFLOPS FP32 |
| Memory | Unified CPU/GPU/NPU memory: 16 / 32 GB LPDDR5-6400 (102.4 GB/s) or LPDDR5X-7500 (120 GB/s); 64 GB variant LPDDR5X-8533 (136.5 GB/s) |
| Video encode | 1 × 8K@30 or 2 × 4K@60 or 4 × 4K@30, H.265/H.264/AV1/MJPEG |
| Video decode | 2 × 8K@30 or 8 × 4K@30 or 32 × 1080p@30, H.265/H.264/AV1/MJPEG |
| Camera ISP | Up to 32 MP, HDR |
| Display | Up to 4 × DP/eDP 1.4b outputs via DPU |
| PCIe | PCIe 5.0, 14 lanes total |
| Network | 2 × 10/100/1000M Ethernet (RJ45 on the reference carrier) |
| Security | On-chip root keys, hardware crypto engine, TEE; OP-TEE at secure EL2, secure boot with customer firmware signing |
| Stock software | Ubuntu 22.04 / ROS 2, Android 14 container, Windows VM; MUSA SDK (CUDA-compatible via musify), Torch-MUSA, vLLM-MUSA |
| Open source | Most of the BSP / IO drivers and software stack open-sourced via Gitee; GPU core driver and low-level security firmware remain closed |

## Porting notes

Points that matter for the EwokOS bring-up, in expected order of work:

- **Existing aarch64 base**: `kernel/platform/aarch64/arch/v8` already provides
  boot and system-level code; the M1000 BSP should build on it. The CPU is
  Arm-based but the exact core IP is not published — read MIDR on the real
  machine early to pin down the ARM architecture revision and page-granule
  support before committing to MMU assumptions.
- **Carrier board dependency**: the E300 is an MXM 314-pin module, not a
  standalone SBC. Bring-up needs an MT reference board (or equivalent
  carrier); the debug UART instance, load addresses, and boot chain must be
  discovered from the carrier's BSP/device tree, not assumed.
- **Boot handoff**: the stock chain runs secure boot firmware with OP-TEE at
  secure EL2, then Linux. EwokOS is device-tree based; extracting the BSP
  device tree from the open-source Gitee release is the cheapest early win.
  Whether EwokOS enters at EL2 or EL1 (and how OP-TEE/secure firmware is
  bypassed or coexisted with) is an open question for the real machine.
- **Interrupt controller**: GICv3 is expected for a modern Arm SoC of this
  class (as on 8gen3), to be confirmed from the BSP device tree; the existing
  GICv3 sysreg backend should be reusable if so.
- **SMP**: 8 homogeneous big cores; bring-up starts single-core, secondary
  cores via PSCI if the firmware provides it (to verify, cf. the raspi5
  PSCI CPU_ON work).
- **>4 GB memory**: 16–64 GB unified memory means every early-boot
  size/address computation must be 64-bit clean; the repo has a history of
  silent hangs from 32-bit overflow exactly at the 2^32 boundary (see the
  raspix ≥4 GB page-table fix).
- **Graphics**: framebuffer first via the DPU + DP/eDP output; the MUSA GPU
  core driver is not open-sourced, so GPU acceleration (g2d/graph, KUDA-class
  compute) is out of scope for the initial port and stays CPU-side. A
  reverse-engineering or vendor-collaboration track would be a separate
  later effort.
- **NPU**: the dual-core NPU (MTNN/MTNNRT stack) is the realistic long-term
  AI target given the closed GPU driver; the K3 A100 `kudacc`/LLM work is
  the closest in-repo precedent for wiring a non-GPU accelerator into the
  LLM inference path. Out of scope for bring-up.
- **Storage / network**: PCIe 5.0 NVMe is the natural storage target (the
  `orin.nano` M.2 NVMe driver is the in-repo reference); the dual GbE
  controller is the first NIC candidate for netd.

## References

- [MThreads MTT E300 product page](https://www.mthreads.com/product/E300)
- [MTT E300 product overview (docs, v1.6.0)](https://docs.mthreads.com/e300/version-1.6.0/e300-doc-online/product_overview/) — module spec table, M1000 SoC structure, BSP/driver architecture, open-source release model
- [NVIDIA DGX Spark README](../../nvidia/dgx.spark/README.md) — sibling pre-port notes for another unified-memory Arm AI SoC
- [SpacemiT K3 README](../../spacemit/k3/README.md) — in-repo precedent for bringing a non-GPU AI accelerator (A100 cores) into the EwokOS LLM path