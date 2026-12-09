# Mac mini M4 (2024) EwokOS port

Status: **porting about to start**. This directory will hold the board support
package for an EwokOS port to the Apple M4 Mac mini (2024, `Mac16,10`). Nothing
here is implemented yet; the parameters below are preliminary notes collected
from Apple's published tech specs and public Apple-Silicon bring-up material,
to be verified against the real machine and its device tree once the port
begins.

## Machine parameters (approximate)

| Item | Parameter |
| --- | --- |
| SoC | Apple M4 (T8132), ARMv9-A aarch64, 3 nm |
| CPU | 10 cores: 4 performance (up to ~4.4 GHz) + 6 efficiency, heterogeneous |
| GPU | 10-core Apple GPU (G16 family), hardware ray tracing, unified memory |
| Neural Engine | 16 cores, ~38 TOPS |
| Memory | 16 / 24 / 32 GB unified LPDDR5X-7500, 120 GB/s bandwidth |
| Page size | Apple Silicon MMU requires **16 KB pages** (4 KB not supported) |
| Interrupt controller | Apple AIC (proprietary, not GIC); FIQ-based delivery |
| Timer | Architectural generic timer with Apple-specific quirks |
| IOMMU | Apple DART per-device IOMMUs; SPMI for power management |
| Storage | Apple ANS NVMe SSD (proprietary controller), 256 GB – 2 TB |
| USB | 3 × Thunderbolt 4 / USB4 (rear), 2 × USB-C 10 Gb/s (front) |
| Display out | HDMI 2.1 + DisplayPort over Thunderbolt; up to 3 external displays |
| Network | Wi-Fi 6E, Bluetooth 5.3, Gigabit Ethernet (10 GbE option) |
| Boot | iBoot chain, no UEFI/ACPI; device tree based, needs a chainloader |
| Console UART | Apple custom UART (Samsung s5l lineage), not PL011 |

## Porting notes

Points that matter for the EwokOS bring-up, in expected order of work:

- **Existing aarch64 base**: `kernel/platform/aarch64/arch/v8` already provides
  boot and system-level code; the M4 BSP should build on it. The 16 KB page
  configuration used by the raspi5 machine is the right starting point, since
  Apple Silicon only supports 16 KB translation granules.
- **Boot handoff**: there is no UEFI on this machine. The expected path is an
  m1n1-style chainloader (as used by Asahi Linux) that installs a device tree
  and hands off at EL2/EL1 with a pre-initialized framebuffer and UART. The
  `zhihe/a210` probe flow is the closest in-repo reference for a firmware
  handoff probe, but the firmware chain itself is entirely Apple-specific.
- **Interrupt controller**: AIC is neither GICv2 nor GICv3; the existing
  `kernel/bsp` GIC code does not apply. A new AIC backend (including its
  FIQ routing and IPI mailbox) is the first major kernel work item.
- **MMU/EL quirks**: Apple cores deviate from standard ARM behavior in several
  system registers and EL2 setup; expect early boot debugging around cache
  maintenance, `VBAR_EL1` placement and the architectural timer.
- **SMP**: heterogeneous 4P + 6E topology; bring-up starts on a single
  performance core, secondary cores released through the AIC/SPMI power
  path rather than standard PSCI.
- **Graphics**: framebuffer first via the chainloader-provided `simplefb`;
  the Apple GPU has no open driver, so g2d/graph acceleration stays CPU-side
  for the initial port.
- **Storage/network**: ANS NVMe, Wi-Fi and Ethernet all sit behind
  Apple-specific or PCIe-attached controllers; plan on USB or network boot
  media early rather than the internal SSD.

## References

- [Apple: Mac mini (2024) tech specs](https://support.apple.com/en-us/121555)
- [EveryMac: Mac mini M4 10 CPU/10 GPU (2024) specs](https://everymac.com/systems/apple/mac_mini/specs/mac-mini-m4-10-core-cpu-10-core-gpu-2024-specs.html)
- [Asahi Linux (Apple Silicon porting reference)](https://asahilinux.org/)
- [m1n1 chainloader (boot handoff reference)](https://github.com/AsahiLinux/m1n1)
- [The Apple Wiki: Mac mini (2024)](https://theapplewiki.com/wiki/Mac_mini_(2024))