# NVIDIA DGX Spark (GB10 Grace Blackwell) EwokOS port

Status: **porting about to start**. This directory will hold the board support
package for an EwokOS port to the NVIDIA DGX Spark personal AI computer
(GB10 Grace Blackwell Superchip). Nothing here is implemented yet; the
parameters below are preliminary notes collected from NVIDIA's published
hardware documentation, to be verified against the real machine and its
firmware tables once the port begins.

## Machine parameters (approximate)

| Item | Parameter |
| --- | --- |
| SoC | NVIDIA GB10 Grace Blackwell Superchip (co-developed with MediaTek) |
| CPU | 20-core Arm: 10 × Cortex-X925 + 10 × Cortex-A725, ARMv9-A aarch64 |
| GPU | Blackwell architecture, 6144 CUDA cores, 5th-gen Tensor Cores, 4th-gen RT Cores |
| AI compute | Up to 1 PFLOP @FP4 sparse (~1000 TOPS) |
| Memory | 128 GB unified LPDDR5x-8533, 256-bit (16 channels), 273 GB/s bandwidth |
| Video | 1 × NVENC + 1 × NVDEC |
| Storage | 1 TB / 4 TB NVMe M.2 SSD with self-encryption (standard NVMe) |
| Network | 10 GbE RJ-45, ConnectX-7 SmartNIC (2 × QSFP, 200 Gb/s aggregate), Wi-Fi 7, BT 5.4 |
| USB | 4 × USB Type-C (one for power delivery) |
| Display out | 1 × HDMI 2.1a with multichannel audio |
| Firmware | UEFI-based boot (DGX OS is Ubuntu-derived); ACPI vs DT handoff to verify |
| Power | 240 W external supply; GB10 SoC TDP 140 W |
| Form factor | 150 × 150 × 50.5 mm desktop SFF, 1.2 kg |

## Porting notes

Points that matter for the EwokOS bring-up, in expected order of work:

- **Existing aarch64 base**: `kernel/platform/aarch64/arch/v8` already provides
  boot and system-level code; the GB10 BSP should build on it. Cortex-X925 /
  A725 support the 4 KB translation granule, so either page configuration is
  viable (unlike Apple Silicon).
- **Boot handoff**: the machine boots UEFI firmware into DGX OS. EwokOS is
  device-tree based, so obtaining or constructing a DTB for GB10 (or adding an
  ACPI-to-DT shim) is an early work item; the firmware entry path and console
  UART must be discovered on the real machine, not assumed.
- **>4 GB memory**: 128 GB RAM means every early-boot size/address computation
  must be 64-bit clean; the repo has a history of silent hangs from 32-bit
  overflow exactly at the 2^32 boundary, so this board will exercise that path
  harder than any existing one.
- **Interrupt controller**: expected GICv3 (Arm server-class IP, as on
  8gen3), to be confirmed from the firmware tables; the existing GICv3
  sysreg backend should be reusable if so.
- **SMP**: heterogeneous 10 + 10 topology; bring-up starts on a single core,
  secondary cores via PSCI if the firmware provides it (to verify).
- **Storage**: the M.2 SSD is standard NVMe, a much better starting point
  than Apple ANS; the `orin.nano` M.2 NVMe driver work is the closest in-repo
  reference.
- **Graphics**: framebuffer first via the firmware-provided GOP; the
  Blackwell GPU stays out of scope for the initial port, g2d/graph
  acceleration stays CPU-side.
- **Network**: the 10 GbE RJ-45 controller is the realistic first NIC target;
  ConnectX-7 (RDMA-class SmartNIC) is far out of scope for bring-up.

## References

- [NVIDIA DGX Spark product page](https://www.nvidia.com/en-us/products/workstations/dgx-spark/)
- [DGX Spark User Guide: hardware overview](https://docs.nvidia.com/dgx/dgx-spark/hardware.html)
- [NVIDIA DGX Spark datasheet (PDF)](https://www.content.shi.com/cms-content/accelerator/media/pdfs/nvidia/nvidia-060425-dgx-spark-datasheet.pdf)
- [Orin Nano README](../orin.nano/README.md) — in-repo NVIDIA board and M.2 NVMe reference