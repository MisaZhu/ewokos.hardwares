# Apple Mac mini (M4) EwokOS port

Status: **porting just started**. This directory will hold the board support
package for an EwokOS port to the 2024 Apple Mac mini with the M4 (or M4 Pro)
Apple Silicon SoC. Nothing here is implemented yet; the parameters below are
preliminary notes collected from Apple's published specifications and the
Asahi Linux bring-up material, to be verified against the real machine and
its firmware tables once the port begins.

## Machine parameters (approximate)

| Item | Parameter |
| --- | --- |
| SoC | Apple M4 (base) / M4 Pro, ARMv9-A aarch64 |
| CPU (M4) | 10 cores: 4 performance + 6 efficiency |
| CPU (M4 Pro) | Up to 14 cores: 10 performance + 4 efficiency |
| GPU | 10-core (M4) / up to 20-core (M4 Pro) Apple GPU, hardware ray tracing |
| AI compute | 16-core Neural Engine, 38 TOPS |
| Memory | Unified LPDDR5X-8533: 16–32 GB @ ~120 GB/s (M4), up to 64 GB @ 273 GB/s (M4 Pro) |
| Storage | 256 GB+ SSD: raw NAND modules behind Apple ANS NVMe controller (not standard NVMe) |
| Network | Gigabit Ethernet (10 GbE option), Wi-Fi 6E, BT 5.3 |
| USB (front) | 2 × USB-C (USB 3, 10 Gb/s), 3.5 mm headphone jack |
| USB (rear) | 3 × Thunderbolt 4 / USB-C (M4) or Thunderbolt 5 (M4 Pro) |
| Display out | 1 × HDMI, plus DisplayPort over Thunderbolt; up to 3 displays |
| Firmware | Apple iBoot + Apple Device Tree (ADT), not UEFI/FDT; signed boot chain with per-machine ownership |
| Form factor | 127 × 127 × 50 mm desktop, ~0.7 kg, internal PSU |

## Porting notes

Points that matter for the EwokOS bring-up, in expected order of work:

- **Existing aarch64 base**: `kernel/platform/aarch64/arch/v8` already provides
  boot and system-level code; the M4 BSP should build on it rather than fork.
- **Boot handoff**: this is the hardest part of the port. Apple machines boot
  iBoot with ADT (not FDT) and enforce a signed boot chain; a third-party OS
  needs the permissive-security path established by the Asahi Linux installer
  (1TR ownership, `kmutil`-style boot policy). The realistic chain is
  iBoot → m1n1 (or an m1n1-derived shim) → EwokOS, with an ADT-to-FDT
  translation or a native ADT parser as an early work item.
- **Page granule**: macOS runs 16 KB pages; Asahi supports both 4 KB and
  16 KB, but parts of the Apple device IP (DART IOMMU in particular) are
  designed around 16 KB. Granule choice against the existing 4 KB v8 base
  must be decided before MMU work starts.
- **Interrupt controller**: Apple AIC, a proprietary controller — no GIC at
  all. A new IRQ backend is required; the AIC generation on M4 must be read
  from ADT, not assumed from M1/M2 code.
- **SMP**: no PSCI. Secondary cores are released through Apple's proprietary
  startup mailbox (m1n1 implements this); bring-up starts single-core.
- **Console**: Samsung-style s5l UART; on the Mac mini the debug UART is
  exposed through a USB-C port in debug-accessory mode — the exact port and
  cable must be discovered on the real machine, not assumed.
- **Storage**: ANS NVMe is non-standard (custom queue/tag semantics, raw
  NAND with Apple-private wear leveling); a dedicated ANS backend is needed
  before any persistent root filesystem. No SD or standard NVMe shortcut
  exists on this machine.
- **Graphics**: framebuffer first via the iBoot-initialized boot framebuffer
  (simplefb equivalent from ADT); the Apple GPU and Neural Engine stay out
  of scope for the initial port, g2d/graph acceleration stays CPU-side.
- **Network**: the built-in Ethernet is the realistic first NIC target;
  the Wi-Fi 6E module (Broadcom, PCIe) is a later item.

## References

- [Apple Mac mini product page](https://www.apple.com/mac-mini/)
- [Apple introduces M4 chip (newsroom, May 2024)](https://www.apple.com/newsroom/2024/05/apple-introduces-m4-chip/)
- [Asahi Linux documentation](https://asahilinux.org/docs/) — the reference Apple Silicon bring-up effort
- [m1n1 bootloader](https://github.com/AsahiLinux/m1n1) — ADT handling, AIC, SMP startup, hypervisor hooks
- [Asahi Linux wiki: hardware notes](https://github.com/AsahiLinux/docs/wiki) — ADT, AIC, ANS, DART internals
- [DGX Spark README](../../nvidia/dgx.spark/README.md) — sibling aarch64 "about to start" port for contrast (UEFI vs iBoot)