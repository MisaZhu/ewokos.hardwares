# SpacemiT K3 EwokOS port

Status: **brought up on hardware (16-core HMP + KUDA + `kudacc` RV64GCV/IME2 + LLM)**.
This directory holds the board support package for the EwokOS port to the
SpacemiT K3 RISC-V SoC (8 × X100 scheduler cores + 8 × A100 AI compute cores
with RVV 1.0 VLEN=1024, IME2, and 8 × 384 KiB TCM). See the
[Quickstart Guide](docs/QUICKSTART.md) ([中文](docs/QUICKSTART.zh.md)) to build,
test in QEMU, boot on-board, and run `kudacc`-compiled CUDA kernels and LLM
inference.

## SoC parameters (approximate)

| Item | Parameter |
| --- | --- |
| Application cores | 8 × SpacemiT X100, RV64 RVA23, 4-issue out-of-order, 2 clusters, up to 2.2 GHz |
| Vector extension | RVV 1.0, VLEN = 256 (X100) |
| Cache | 64 KB L1 I + 64 KB L1 D per core, 4 MB L2 per cluster (8 MB total) |
| Virtual memory | SV39 (3-level page tables, 39-bit VA) |
| AI cores | 8 × SpacemiT A100 (RVA23*, RVV 1.0 VLEN = 1024, 60 TOPS @INT4 sparse) |
| Management core | Dual-core RT24 (RV64, 6-stage in-order), runs system firmware |
| Interrupts | RISC-V AIA: APLIC + ACLINT + IMSIC (512 wired interrupts, S-mode MSI 512) |
| Memory | 64-bit LPDDR5-6400 / LPDDR4x-4266, up to 32 GB, ~51 GB/s peak |
| On-chip | 128 KB Boot ROM, 512 KB SRAM shared by AP and RT24 |
| GPU | IMG TBDR 3D engine: OpenGL ES 1.1/3.2, EGL 1.5, OpenCL 3.0, Vulkan 1.3, 128 KB SLC |
| 2D accel | V2D block: format conversion, rotate, mirror, scale, crop, fill, alpha blend |
| Display | Dual DPU, up to 2 × 3840×2160@60; DPU0: MIPI-DSI (8-lane) or DP/eDP, DPU1: DP/eDP only |
| Video | Quad-core VPU up to 1 GHz, 4K@180 decode / 4K@90 encode (H.265/H.264/VP8/VP9) |
| Storage | eMMC 5.1, UFS 2.2 (bootable), SDIO 3.0, SPI Flash, NVMe over PCIe |
| PCIe | 8 × Gen3 lanes, RC & EP modes, hot-plug |
| USB | 3 × USB 3.0 host, 1 × USB 3.0 DRD (Type-C), 1 × USB 2.0 host |
| Network | 4 × GMAC (RGMII/RMII/MII) with TSN |
| Serial | 17 × 8250-compatible UART (11 AP + 6 RCPU domain), up to 3.6 Mbps on 4 high-speed UARTs |
| Other I/O | 6 × SPI, 2 × eSPI, 9 × I²C, 10 × CAN-FD, 30 × PWM, 4 × MIPI-CSI |
| Security | PMP/ePMP/IOPMP, secure boot, RVH 1.0 + IOMMU virtualization |
| Power | TDP 15–25 W, industrial –40 °C to +85 °C |

## Porting notes

Points that matter for the EwokOS bring-up, in expected order of work:

- **Existing RV64 base**: `kernel/platform/riscv/arch/rv64` already provides
  boot and system-level code; the K3 BSP should build on it rather than fork.
- **Boot handoff**: Boot ROM → vendor firmware (RT24) → OpenSBI/U-Boot is the
  assumed chain, similar to the `zhihe/a210` probe flow. Early console should
  reuse the firmware-initialized 8250 UART; load addresses and the debug UART
  instance must be read from the board device tree, not assumed.
- **Interrupt controller**: K3 uses AIA (APLIC/IMSIC), not the classic PLIC.
  The rv64 IRQ path needs an AIA backend before SMP or device interrupts work.
- **MMU**: SV39 matches the existing rv64 page-table code; note the core is
  RVA23 so `svvptc`/`sfence` behavior should be re-checked against the manual.
- **SMP**: 8 X100 cores in 2 clusters; bring-up starts single-core, secondary
  cores via SBI HSM. A100 AI cores and RT24 stay out of the EwokOS scheduler
  for the initial port.
- **Graphics**: framebuffer first via DPU/DSI or DP; the IMG GPU and V2D block
  are later candidates for the g2d/graph acceleration layer.

## Documentation

In-tree docs:

- [Quickstart guide](docs/QUICKSTART.md)
  ([中文](docs/QUICKSTART.zh.md)) — end-to-end build, `kudacc` CUDA-to-RISC-V
  compilation, boardless QEMU verification, NFS/SSH setup, `k3_rvk_check`, and
  GGUF LLM inference on 8 × A100 cores.
- [K3 hardware debug flow](docs/K3_HW_DEBUG_FLOW.md)
  ([中文](docs/K3_HW_DEBUG_FLOW.zh.md)) — verified real-board debug
  chain on `k3_com260_ifx` (bb MCP reset/log via Pico UART+GPIO bridge, U-Boot
  env, fastboot loading over Type-C), with the measured pitfalls; EwokOS
  on-board loading open items are tracked in its §5.

EwokOS wiki (<https://github.com/MisaZhu/ewokos/wiki>, source under
[`docs/wiki/`](https://github.com/MisaZhu/ewokos/tree/master/docs/wiki) in the
main repo) — chapters most relevant to this port:

- [03 The First Bare-Metal Program](https://github.com/MisaZhu/ewokos/wiki/03-baremetal) — boot flow, MMIO and hand-written UART output
- [05 Memory Management & the MMU](https://github.com/MisaZhu/ewokos/wiki/05-mmu) — page tables and kernel memory layout (SV39 on K3)
- [06 Interrupts & Timers](https://github.com/MisaZhu/ewokos/wiki/06-interrupt) — interrupt handling layers and the clock heartbeat (AIA backend on K3)
- [23 Cache Maintenance](https://github.com/MisaZhu/ewokos/wiki/23-cache) — portable cache/TLB API, DMA handoff and SMP broadcast
- [27 GPU Support Across the Mainstream Platforms](https://github.com/MisaZhu/ewokos/wiki/27-gpu) — g2dd daemon/IPC shape and shader-compiler contract, the reference for the K3 IMG GPU/V2D path
- [28 KUDA: a CUDA-Compatible Compute Layer](https://github.com/MisaZhu/ewokos/wiki/28-kuda) — core/BSP split and link contract behind `system/libs/kuda`, the reference for the K3 A100 backend

## References

- [SpacemiT K3 datasheet (docs-chip)](https://github.com/spacemit-com/docs-chip/blob/main/en/key_stone/k3/k3_docs/k3_ds.md)
- [SpacemiT K3 product brief (60 TOPS RVA23 AI CPU)](https://forum.spacemit.com/uploads/short-url/60aJ8cYNmrFWqHn4ddwwSzMLjlY.pdf)
- [Sipeed K3 (RISC-V desktop AI computer, module/carrier material)](https://sipeed.com/k3)
- [Phoronix: SpacemiT K3 Pico-ITX initial benchmarks](https://www.phoronix.com/review/spacemit-k3-pico-itx)
- [Zhihe A210 boot probe README](../../zhihe/a210/README.md) — reference RV64 bring-up flow