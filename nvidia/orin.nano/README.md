# EwokOS on NVIDIA Jetson Orin Nano (Tegra234)

Minimal bring-up port of EwokOS to the Jetson Orin Nano Developer Kit
(p3767 module + p3768 carrier, Tegra234/T234 SoC, 6x Cortex-A78AE, aarch64).
Modeled on `machines/qcom/8gen3`: NVIDIA EDK2 UEFI loads `BOOTAA64.EFI`,
which hands the kernel a bootinfo page and a boot RAMFS; the default policy
boots the persistent rootfs from external media (SD/NVMe/USB) and falls back
to a serial rescue shell on the boot RAMFS if no rootfs backend succeeds.

**Scope:** kernel BSP (GICv3, UARTC, ARM generic timer, PSCI SMP) + UEFI
loader + ramdisk-only root filesystem with serial shell + Ethernet
(RTL8168 on PCIe C8) + BPMP/PCIe foundation + I2C/GPIO/SDHCI peripherals +
USB xHCI controller bring-up + NVMe storage (M.2 Key-M on PCIe C4, polled
user-space driver, ext3 via sdfsd). No display/WiFi data path yet; USB device
classes and SDHCI switchroot integration are follow-ups.

## Hardware map (sources: upstream `tegra234.dtsi`, hvisor Orin board config)

| Device | Address / value |
| --- | --- |
| DRAM | `0x80000000` .. `0x280000000` (8GB module) |
| GICv3 GICD / GICR | `0x0f400000` / `0x0f440000` (2MB, stride `0x20000`) |
| Debug UART (UARTC, AON) | `0x0c280000`, 16550-compatible, reg-shift=2, 115200 8N1 |
| Timer | ARM generic virtual timer (CNTV), PPI 27, CNTFRQ 31.25MHz |
| Cores | from the firmware DTB `/cpus` (6 on Orin Nano, 8 on Orin NX 16GB) |
| PSCI | TF-A BL31, SMC `0xC4000003` (CPU_ON) |

Tegra234 MPIDR layout is **Aff2=cluster, Aff1=core-in-cluster, Aff0=0**
(Nano: cluster0 Aff1 0..3 + cluster1 Aff1 2..3; NX 16GB: clusters 1 and 2,
Aff1 0..3 each). The generic Aff0|Aff1 core-id merge drops Aff2 and collides
across clusters, so logical ids come from an MPIDR table: the loader walks
the firmware DTB `/cpus/cpu@*` nodes, puts the core it runs on first and
publishes the list in the bootinfo (v2). `bsp/gic_v3.c` loads that table and
`bsp/early_vectors.S` resolves the id with the MMU off by reading the
bootinfo page at its physical address; GIC SGIs carry Aff2. One build
therefore boots both boards, and the loader also picks the display policy
from the board identity (see the framebuffer hand-off below).

Kernel VM: `KERNEL_BASE=0x4000000000`, 16K pages. The shared kernel caps the
user MMIO window at 128MB, so the window is anchored on the AON cluster
(`0x0c000000`, 4MB; UARTC at offset `0x280000`) with a dedicated GIC window
at virtual offset `0x04000000`.

## Boot chain

```
MB1/MB2 -> TF-A BL31 (EL3, PSCI) -> NVIDIA EDK2 UEFI (EL2)
  -> \EFI\BOOT\BOOTAA64.EFI
     loads \orin\KERNEL.BIN + \orin\INITRAMFS.IMG from the ESP,
     fills bootinfo at 0x80070000 (magic "EORN", UEFI memory map,
     reserved regions, ramdisk, GOP fb, DTB /model),
     ExitBootServices, disables the EL2 MMU, jumps to 0x80080000
  -> kernel .init (physical) -> high-half kernel -> /sbin/init
     default rootfs policy: switchroot to external media (rootfs=sd);
     serial rescue shell on /dev/tty0 only if no external rootfs is usable
```

Jetson UEFI runs at **EL2**: the loader clears `SCTLR_EL2` (not just
`SCTLR_EL1`) before the jump; the shared `boot.S` then performs the
EL2->EL1 drop itself. `boot.S` also sets `ICC_SRE_EL2` (SRE|DIB|DFB) on the
EL2 path before `eret`: `ICC_SRE_EL1.SRE` is RAZ/WI while `ICC_SRE_EL2.SRE=0`,
so without this the kernel's GICv3 system-register accesses would trap.
This covers both the boot core and PSCI secondaries (which TF-A also enters
at EL2).

## First-boot serial diagnostics

The kernel prints a bring-up trace on UARTC (gated by the loader's UART
probe, `bootinfo.serial_flags` bit0). Expected lines, in order:

```
orin: model=<DTB /model> cores=6 ram=<N>MB serial=1
orin: bootinfo rd=0x.../<N>KB flags=0x1 resv=<N> fb=0x...
orin: gic boot-core=0 gicr=6/6 spi-aff=0x0
orin: PSCI CPU_ON core 1 mpidr=0x100 ok
... (cores 2..5)
```

`gicr=6/6` confirms the redistributor affinity walk matched all cores;
`WARNING gicr affinity match incomplete` means the MPIDR table disagrees
with the hardware. A missing `PSCI ... ok` line (or `failed: 0x...`) pins a
secondary bring-up fault. If nothing appears after the loader's
`post-EBS UARTC raw K`, the kernel stalled before `sys_info_init_arch`
(MMU/vector bring-up) — check the EL2 jump and early page tables first.

If the bootinfo hand-off is corrupt (bad magic/version), the kernel still
enables UARTC (`orin_serial_on=1`) and prints `WARNING bootinfo invalid`, so
a broken hand-off is diagnosable rather than silent. Unhandled exceptions
use the shared vector dump (`sync_exception_handle`/`dump_ctx`): PID/CMD,
EC/FSC names, pc/lr/sp/spsr, ESR/FAR and all GPRs over UARTC.

## Rescue-shell debug tools

The default initramfs packs only the boot-essential baseline (init/core/vfsd/
sdfsd/switchroot, serial console/login/session, and the bootstrap daemons in
init.ramfs.rd).  Add inspection utilities only for a specific test
(`DEBUG_TOOLS="..."` or `WITH_DEBUG_TOOLS=1`):

- `mmio read <hex>` / `mmio write <hex> <val>` — peek/poke the AON MMIO
  window (`sysinfo.mmio`, `0x0c000000`+4MB). UARTC is at `0xc280000`, e.g.
  `mmio read c280014` reads the LSR (`0x60` = TX idle/alive). The tool is
  bounded to that one window; GIC state is reported by the kernel boot
  diagnostics instead.
- `sysinfo` / `svcinfo` — kernel `sys_info` (cores, memory pools, MMIO,
  platform hand-off) and registered services.
- `devcmd` — send commands to a device node (e.g. uartd).
- `ps` / `top` / `dump` / `elfinfo` — process and memory inspection.
- `cat ls echo grep find head more wc df mount vi ...` — file/fs editing.

`SYS_MEM_MAP_NOCACHE` is gated only by the caller's `CAP_FRAME` capability (plus a
guard against mapping over the kernel core); root drivers use it for the AON
window, the GIC window, the ramdisk and the framebuffer.

## Build

Requires the `aarch64-none-elf` toolchain (GCC 14.3 tested), python3, and
e2fsprogs (`mke2fs`, `e2cp`; Homebrew paths on macOS).

```sh
export PATH=/path/to/aarch64-none-elf/bin:/opt/homebrew/bin:$PATH

make -C machines/nvidia/orin.nano/kernel          # kernel.bin (SMP, cores from the DTB)
make -C machines/nvidia/orin.nano/kernel SMP=no   # kernel_up.bin (optional)
make -C machines/nvidia/orin.nano/system          # build_aarch64/ rootfs
make -C machines/nvidia/orin.nano/efi             # BOOTAA64.EFI + kernel.bin
                                                  # + initramfs.img (16MB ext3,
                                                  #   boot-essential baseline)
```

## Deploy

Copy to the FAT32 ESP of the boot medium (SD card / USB / NVMe):

```
EFI/BOOT/BOOTAA64.EFI   <- efi/BOOTAA64.EFI
orin/KERNEL.BIN         <- efi/kernel.bin
orin/INITRAMFS.IMG      <- efi/initramfs.img
```

The loader also accepts `\KERNEL.BIN` / `\EFI\BOOT\KERNEL.BIN` (same for
INITRAMFS.IMG) and a GRUB-style LoadFile2 initrd. Boot the medium from the
UEFI boot menu (or the UEFI shell: `fs0:\EFI\BOOT\BOOTAA64.EFI`).

**Rebuild kernel and initramfs together.** The kernel's `SYS_GET_SYS_INFO`
rejects any caller whose `sizeof(sys_info_t)` differs from its own, so a
userspace rebuilt against newer headers than the running `kernel.bin` fails
early (sdfsd `-b` reports `boot initramfs unavailable`). When repacking the
ramfs with rebuilt system outputs, rebuild `kernel/` and redeploy `KERNEL.BIN`
alongside `INITRAMFS.IMG`. For PXE/HTTP boot the engine serves the TFTP-root
`INITRAMFS.IMG.LZ4` (not the `orin/` copy); update both.

## Serial console

**J14 debug header** (under the module, SODIMM pins 236/238 =
UART2_TXD/RXD), 115200 8N1, 3.3V TTL. **Not** the 40-pin header (that one is
UARTA). Login: `root` / `root`.

The firmware (SPE/TCU + UEFI) leaves UARTC clocked and programmed; neither
the loader nor the kernel reprograms the baud rate. The loader probes the
UART (EFI Serial I/O first, raw LSR/TX probe otherwise) and tells the kernel
through `bootinfo.serial_flags` whether UARTC is usable.

## Verification status

Verified (build-only, no Orin hardware attached):

- SMP and UP kernels build clean; `__entry` is the first image byte;
  boot.S core-id hooks and `__core_id -> orin_core_id` confirmed by objdump.
- Loader builds to PE32+ (subsystem 10); EL2-aware MMU-off jump confirmed
  by objdump; bootinfo layout matches `bsp/hw_arch.h` field-for-field.
- `boot.S` EL2 path sets `ICC_SRE_EL2` before `eret` (objdump: `msr
  icc_sre_el2` at `__entry+0x1c`); bring-up diagnostics (bootinfo/GIC/PSCI)
  confirmed present in the linked image.
- Full system tree builds; init resolves `/drivers/orin.nano/uartd`
  (machine_conf.h); default initramfs stages the boot-essential baseline with
  kernel.conf rootfs=sd (external media; no `/etc/init.rd`); `SELF_ROOT=1` is
  an explicit test-only override for self-root rescue-shell images.
- MPIDRs, UART/GIC/DRAM addresses cross-checked against upstream
  `tegra234.dtsi` and the hvisor Orin Nano board config (both agree).

NOT verified (needs the board):

- Actual boot on hardware: MB1/MB2/UEFI hand-off, EL2 jump, MMU bring-up,
  GICv3 redistributor discovery, timer tick, PSCI secondary bring-up.
- UARTC wiring/clocking assumptions (J14 header, firmware-initialized baud).
- UEFI memory-map/reserved-region handling on real Jetson firmware (the
  32-entry resv table merges adjacent regions; overflow logs a warning).

Assumptions to check first on hardware:

- The boot core is whatever UEFI started on; the loader puts it at logical id
  0, which is what the shared kernel's boot path assumes.
- The kernel window `0x80080000` (RAM base + 512KB, matching the Linux/Tegra
  Image convention) and the bootinfo page `0x80070000` are claimed with
  AllocatePages before any file buffers are read; the low 512KB
  (`0x80000000..0x8007ffff`) is left as the firmware/boot gap.
- PSCI CPU_ON with the DTB MPIDRs wakes every core the firmware lists (6 on
  the Nano, 8 on an NX 16GB). A DTB the loader cannot parse degrades to the
  boot core alone and says so on the console.

Firmware state (cross-checked against upstream `tegra234.dtsi`):

- The TCU node (`nvidia,tegra234-tcu`) is `status = "disabled"` upstream:
  Linux drives UARTC directly with the 8250 driver, so SPE/TCU does not own
  the console after boot and raw 16550 access is correct.
- There is **no AP-side watchdog node** in `tegra234.dtsi`; the T234 WDT is
  BPMP-managed. The loader therefore does not poke any watchdog (no verified
  address/sequence; a blind write could trigger a reset). If a production
  firmware leaves a WDT armed, that is a separate, board-specific fix.
- The generic timer is the virtual timer (GIC_PPI 11 = INTID 27, level-low),
  matching `bsp/timer.c` / `ORIN_GIC_TIMER_IRQ`.

## Networking (Ethernet, bring-up)

The devkit RJ45 is a **Realtek RTL8168** gigabit NIC on **PCIe C8**
(`pcie@140a0000`, pci-domain 8) — *not* the SoC MGBE (those are wired only on
AGX Orin). The driver stack mirrors the qcom port:

```
libbsp/bsp_pcie.c  enumerate C8 via ECAM (inherit UEFI), return RTL8168 BAR0
libbsp/bsp_eth.c   RTL8168 MAC, polled TX/RX rings (r8169 register layout)
drivers/net        /dev/eth0 vdevice glue (shared net.c)
drivers/netd       shared TCP/IP stack on /dev/net0 (DHCP by default)
```

`init.ramfs.rd` starts `net /dev/eth0` then `netd /dev/net0 /dev/eth0`
(best-effort: if the NIC is absent the serial console is unaffected). Inspect
with `devcmd /dev/eth0` (prints `bsp_eth_stats`: link/speed, rx/tx counters,
PHYstatus) and `sysinfo`.

**Inherit-UEFI approach (no BPMP / root-complex bring-up).** Jetson UEFI
enumerates C8 + RTL8168 for PXE; the driver assumes that state survives
ExitBootServices and only reads config space through ECAM (`0x3530000000`)
and drives the MAC. This deliberately avoids the large BPMP IVC + Tegra PCIe
RC foundation. Assumptions to verify on hardware:

- UEFI leaves C8 powered/clocked and the RTL8168 enumerated (ECAM readable,
  BAR assigned in the non-prefetchable window `0x3528000000`+128MB).
- The PCIe SMMU for C8 is bypass/identity so the NIC bus-masters to the
  kernel DMA32 pool physical addresses directly.
- BAR0 is mapped as a fixed 256KB region (live BARs are never resized).

If UEFI does *not* leave C8 up, `bsp_eth_init` falls back to **cold-own**:
`bsp_pcie_cold_own(C8)` brings the root complex up via BPMP and re-enumerates
(see the PCIe foundation below).

## PCIe foundation (BPMP IVC + cold-own RC)

The full PCIe bring-up path is implemented for when firmware does not leave a
controller up, and as the prerequisite for any C1 (WiFi) work:

```
libbsp/bsp_bpmp.c  BPMP IVC client: HSP_TOP0 doorbells (0x03c00000) + shared
                   SRAM ring (tx 0x40070000 / rx 0x40071000, non-cacheable).
                   MRQ_CLK(22)/RESET(20)/PG(66)/UPHY(69). Polled (no IRQ).
libbsp/bsp_pcie.c  cold-own: UPHY ctrl on -> PG on -> clk enable -> APB reset
                   deassert -> P2U PHY -> appl (RP mode, DBI/iATU base) ->
                   core reset deassert -> DBI root-port -> LTSSM link (L0).
                   C1/C8 window + BPMP resource IDs from tegra234.dtsi.
drivers/pcied      C1 host-bus owner: cold-owns Key-E, enumerates the WiFi
                   card, publishes /dev/pcie0 snapshot (qcom ownership model).
                   Optional: the endpoint drivers claim the controller
                   themselves, exactly like drivers/net claims C8.
libbsp/bsp_wifi.c  RTL8822CE stage 1: BAR2 map, 8/16/32 + DBI/MDIO access,
                   8822C power sequence, EFUSE -> MAC, firmware download over
                   the reserved-page TXBD path + on-chip DDMA.
```

`bsp_pcie_cold_own` logs each stage (BPMP / appl-DBI / LTSSM) so a hardware
bring-up failure can be pinned. **It is hardware-verified on all three populated
slots**: C8 (RTL8168 Ethernet, gen1 x1), C4/C7 (NVMe) and C1 (RTL8822CE,
`link up (L0, data link layer up)`, gen1 x1). The two faults that used to kill
C1 were the wrong APB reset id (121 = core 0, must be 122) and the Tegra194-style
P2U tuning, which needs no programming on Tegra234 — see the WiFi section below.
The inherit-UEFI route is *not* available after ExitBootServices: every PCIe
power domain reads back off.

## NVMe storage (M.2 Key-M, PCIe C4)

The M.2 Key-M 2280 slot hangs off PCIe controller C4 (pcie@14160000, 4 lanes).
`libbsp/nvme.c` is a polled user-space driver that cold-owns C4 through BPMP,
trains the link, assigns BAR0 and drives admin + I/O queue pairs against the
mapped BAR; `bsp_nvme.c` adapts it to the shared `sd` block contract and
`sdfsd` serves ext3 on top. The p3768 carrier also wires a second Key-M slot
on C7 (x2); `orin_nvme_scan` tries C4 then C7.

**Link ceiling.** Orin Nano negotiates Gen3 x4 (the endpoint may advertise
Gen4/Gen5). The Tegra234 root port's DevCap caps MPS at 256 B, so TLP overhead
(~8%) puts the effective sequential ceiling at ~3459 MiB/s, below the raw
3756 MiB/s Gen3 x4 rate. MRRS is set to 4096 B. Measured on a Predator GM9000
1TB (Gen5 x4 endpoint, DRAM-less, no HMB requested):

| path | rate |
| --- | --- |
| raw block read (nvprobe, no copy-out) | 3459 MiB/s |
| block read with copy-out / `nvme_read` | 3418–3424 MiB/s |
| pipelined block write | 3263–3326 MiB/s |
| file read, 16 MB zero-copy requests | 3021–3243 MiB/s |
| file write, 16 MB zero-copy requests | 2644–2942 MiB/s |
| file 1 MB requests (shm bounce / read-ahead) | read 941 / write 1379 MiB/s |

File I/O tracks the block ceiling: the filesystem overhead is essentially
eliminated for large requests.

**Read path.** Reads ≥1 MB use a batched streaming pipeline (4 arena slots ×
depth 15, one SQ slot kept free so a stalled controller never sees tail==head
as an empty queue). The read arena is cacheable, so copy-out is a single-core
NEON memcpy (~4 GB/s, already above the link rate); a per-batch second pthread
only added scheduler jitter. A caller DMA buffer (≥4 MB, `dma_alloc_cached`)
takes the zero-copy path: the device fills it directly, no bounce.

**Write path.** Writes ≥1 MB use the same slot pipeline. A caller DMA buffer
(≥4 MB) takes the zero-copy write chain end to end: libc `dev_write` (shm_id=-2
sentinel) → vdevice `write_phys` → sdfsd `sdext_write_phys` → `ext3_write_phys`
(`write_blocks_phys`) → `bsp_nvme_write_phys` → `nvme_write_phys`, so the device
reads the caller's buffer with no shm/arena copy. `sdfsd`'s lock-held write
chunk is raised to 4 MB on this machine via the weak `bsp_sdfsd_write_chunk`
hook (slow SD backends keep the 32 KB default for reader fairness).

**ext3/sdfsd fixes behind the file rates.** The ext3 write path used to re-read
both indirect levels for every 4 KB block (raw `ext3_read_blk` misses on clean
metadata); routing the map walk through the persistent `ext3_read_indirect_block`
cache and batching allocation per leaf (`ext3_leaf_run`) removed the metadata
read amplification. `jbd_revoke`/`jbd_cancel_revoke` were O(n) linear scans that
became O(n²) after a truncate freed many blocks; a hash membership index fixed
that. `sdext_unlink` stripped the VFS mount prefix before resolving inside ext3
(whose root IS the mount point), so `rm` works on mounted files (it previously
failed with a misleading "Permission denied").

**Drive caveat.** The GM9000 is a DRAM-less consumer drive with dynamic SLC
cache. Sustained writes beyond the cache fall back to TLC-direct + GC (~40
MiB/s observed after ~35 GB of cumulative writes); small bursts stay in cache
at the rates above. Idle GC recovers the cache. Repeated truncate/realloc of
one file fragments its extents and degrades writes (leaf runs break to QD1);
fresh contiguous files are unaffected.

**Tools.** `nvprobe` (scan/bench/sweep/write/wsweep; write paths are destructive
and require a literal `confirm`) measures the block layer; `filebench`
(`<path> <MB> [req_kb] [w|r|wr|W]`) measures the file layer with a DMA buffer so
large requests take the zero-copy paths, and verifies integrity in a separate
untimed pass. `nvprobe` and `sdfsd` must not own the controller at the same time
(nvprobe re-inits CC.EN); kill the sdfsd mount daemon before raw block tests.

## WiFi (RTL8822CE, PCIe C1) — bring-up stages

The Orin Nano Super ships a Realtek **RTL8822CE** (PCI ID `10ec:c822`, register
window in **BAR2**, 64 KiB) on PCIe C1 / M.2 Key-E; BT hangs off USB2. The
original devkit's Key-E slot is empty.

RTL8822CE is **softmac**: scan / auth / association / 4-way handshake have to be
driven by the host. EwokOS has no mac80211, but it already solves this for a
softmac PCIe part — the MT7925 driver on `nvidia/dgx.spark` implements its own
userland MLME + WPA2 and exposes the shared `/dev/wl0` protocol that `netd`,
`xwifi` and `wificonf` use. The RTL8822CE port follows that shape, staged:

| stage | content | status |
| --- | --- | --- |
| 1 | C1 controller, BAR2 window, 8/16/32-bit + DBI/MDIO access, chip ID, MAC power sequence, EFUSE → permanent MAC, firmware download, `/dev/wl0` skeleton | **board-verified** |
| 2 | HDMA TXBD/RXBD rings, FIFO page split, H2C queue, 8822C MAC init, C2HEVT capability report | **board-verified** |
| 3 | BB/AGC/RFK/RF-radio tables loaded, 3-wire RF read/write, 2.4G+5G channel set + LCK/IQK, 802.11 frames received, **active scan (probe requests) with an AP list on `/dev/wl0`** | **board-verified** |
| 4 | open-system auth + association (`connect <ssid> [pass]`), WPA2-PSK 4-way handshake, hardware CCMP data path, netd integration (DHCP over WiFi) | **board-verified** |

Board evidence (stage 1):

- `pcied`/`wifiprobe attach`: link trains to **gen1 x1**, `10ec:c822 class
  028000 @01:00.0 BAR2(64) size=10000 pci=40000000 phys=20a8000000 cmd=0006`.
- `REG_SYS_CFG1 = 0x0c493d3d` → **cut D, 2T2R** (the RTL8822CE part).
- EFUSE: 512-byte physical dump decoded to the 768-byte logical map, giving
  **MAC `9c:c7:d3:89:b0:63`** (Realtek OUI), `rfe_option=1`, `crystal_cap=0x4a`,
  `channel_plan=0x7f`, thermal meters `29/32`. The logical map's PCIe block at
  `0x126` reads back `ec 10 22 c8 / 3b 1a 51 37`, identical to the config-space
  vendor/device and subsystem IDs, which validates the header walk.
- Firmware `rtw88/rtw8822c_fw.bin` (202,600 B) loads through the reserved-page
  TXBD path + on-chip DDMA with checksum, and `REG_MCUFW_CTRL` reaches
  **`0xc078` = FW_READY** → `firmware running (version 9.9.15)`.
- `devcmd /dev/wl0 state` → `state=ready, mac_ready=true, fw_ready=true`.
- Stage 2: rings for all eight TX queues + the 128-entry MPDU RX ring are
  accepted by the MAC, `rtw_mac_init` leaves **REG_CR = 0xff** (HCI/protocol/
  sched/TX/RX DMA and MAC TX/RX all enabled) with reserved-page boundary 1938
  and 64 high-priority pages free; the H2C general-info and phydm packets are
  **consumed** (REG_H2C_PKT_READADDR catches up to WRITEADDR), and the firmware
  answers the C2HEVT mailbox with `hw cap hci=04 bw=07 ptcl=03 ant=2 nss=2`
  (PCIe, 20/40/80 MHz, 2 antennas, 2 streams).
PHY tables (stage 3): rtw88 keeps the BB/AGC/RF-radio values in *conditional*
tables (if/elif/else over cut / interface / RFE / package, `rtw_parse_tbl_phy_cond`
with the `rtw_phy_cond` bitfield layout). The selection is fixed for a given
board, so `system/libs/bsp/tools/gen_rtw8822c_tables.py` replays that state
machine offline and emits only the rows that reach hardware — 88,704 words
become 5,685 (bb 1289, agc 450, rfk 2460, rfA 789, rfB 697) in
`src/rtw8822c_tables.h`, and the driver needs no interpreter. Reception on air:
after `phy_init` + `set_channel` the chip reports `rf18=0x030001` (2G band bits
plus channel) and the MPDU ring delivers **real 802.11 frames** while hopping
channels 1..11: beacons (`fc=0080`, 178–385 B), probe responses (`fc=0040`),
action frames (`fc=00d0`) and data (`fc=4208` to the 01:80:c2 IEEE 802.1x group
address), `polled=27 bad=0 tagerr=0`. `rf18` tracks the channel exactly
(`0x030001`…`0x03000b`). Two RX-desc gotchas were needed to get there: the
`DRV_INFO_SIZE` nibble counts **8-byte** units (using it raw points the callback
into the PHY-status block, which looks like a constant repeating frame header),
and `PKT_LEN` is already the body length (rtw88 sizes its skb as
`pkt_len + pkt_offset`), so subtracting the offset truncates every frame.
Scan on the board (`wland /dev/wl0`): `scan` hops channels 1..11 (200 ms dwell +
one probe request per channel on the MGMT queue, port 0 MAC at 0x0610), and
`list` returns the APs found in one pass.  Passive beacons alone gave 7 APs;
with probe requests it finds **14** on 2.4 GHz alone, including ones that never
beacon for us (`ZTE-64f55y-2.4G`, `QA-MER1`, `Xiaomi_portal认证网络` — UTF-8
SSID decoded).  The 5 GHz branch (`_bb_5g` + band/RFSI bits in RF 0x18, e.g.
`rf18=0x013124` for ch36 and `0x033184` for ch132) takes the full 1..13 + UNII
sweep to **32 APs**, e.g. the same SSID `M` seen on ch1 (2.4G) and ch40 (5G) —
e.g.
`M 44:df:65:e1:4c:c3 rssi -38 ch1 WPA2/CCMP`, `JC-533A-001 3c:cd:57:f8:8c:ce
-56 ch6`, `ROKID.GUEST/ TEST/ TC` on ch11 at -68..-70, plus two hidden-SSID
BSSIDs. RSSI comes from the PHY status page (pwdb − 110), so it is approximate
(no CCK-gain correction yet).
Beacon/probe-response elements start at body offset **36** (24-byte header +
8-byte timestamp + 2-byte interval + 2-byte capability) — using 40 silently
yields no SSID, so a scan completes with `scan_ready=true` and an empty list. Verified:
`bb 0x1d0c` goes `0x00010000 → 0x00410000` (the table's own value) and RF
address 0 reads back `0x030000` on both paths, i.e. the SIPI 3-wire RF interface
(0x1808 / 0x4108) works.

Stage 4 (auth, WPA2-PSK, CCMP, netd): `connect <ssid> [pass]` runs open-system
auth + association (RSN IE WPA2-PSK/CCMP in the assoc request) and then the
EAPOL-Key 4-way handshake in `drivers/wlan/wpa.c` (PBKDF2-SHA1 PMK, HMAC-SHA1
PRF/MIC, RFC 3394 GTK unwrap; primitives in `aes.c`/`pbkdf2.c`, validated
against RFC 3394 / RFC 2202 / PBKDF2 test vectors).  Keys go into the MAC's
security CAM (`bsp_wifi_install_key`, 8 dwords per entry via 0x670/0x674):
pairwise PTK at entry 4, group GTK at entry `gtk_index` (key id from the EAPOL
GTK KDE).  Data frames use the BE queue with the 8-byte CCMP header and
`sec_type=3` so the MAC encrypts/appends the MIC; RX is decrypted by the MAC
(CAM lookup) and converted FromDS 802.11 -> Ethernet into a 256-entry queue.
`wland` implements the netd contract (batched `[u16 len][frame]` read/write,
`NETDEV_RX_BATCH_QUERY`/`NETDEV_LINK_QUERY`, dcntl MAC/rx-pending/link-state,
`check_poll_events`, `vfs_wakeup`) and a data thread that polls RX, drains the
TX queue and handles deauth/disassoc from the AP.  Board result:
`state=connected`, `conn_msg="connected WPA2-PSK CCMP ch 1 aid 4"` and, after
`/bin/ipcserv /drivers/netd /dev/net1 /dev/wl0`, DHCP assigns `10.91.8.217/23`
(gateway `10.91.8.1`) — plaintext and CCMP TX/RX both verified end to end.
(Test credentials are not recorded in this repository.)

Why management TX was stuck in the TX pages and never radiated (found during
stage 4): the MAC accepted descriptors and allocated TX pages (`0x023C`
EXTRA priority `avail` dropped from 64 to 26 after a scan, rtw88's
`__rtw_mac_flush_prio_queue` criterion) but no frame completed.  The missing
piece was the **WLAN-only coexistence init** (`rtw8822c_coex_cfg_init`,
`coex_cfg_gnt_fix`, shared-antenna coex table `0x6C0/0x6C4=0x55555555`,
`0x6C8=0xf0ffffff`, PTA/GNT bits, LTE-coex indirect registers) plus
`rtw_sec_enable_sec_engine()` and the STA port's `REG_BCN_CTRL(0x550)=0x08`.
With it, a scan's 38 probe requests allocate and release pages (`mg_pg`
returns to 64), auth/assoc complete and the C2H TX report arrives.

Further traps fixed on the way to a working WPA2 link:
- `bsp_wifi_ww_mask/wl_mask` shift `val` left by the mask's low bit — pass the
  unshifted value.  Passing `1<<9` for `REG_CR` bit9 (`SEC_ENGINE_EN`) wrote
  zero; with the SEC engine off, installing the group CAM entry made the MAC
  hang its RX path as soon as it tried to decrypt a multicast frame.
- The RX ring keeps the 4-byte FCS; EAPOL parsing must strip it (otherwise the
  EAPOL length field does not match and every M1 is rejected as malformed).
- EAPOL frames must be sent as plain Data ToDS (24-byte header): QoS Data
  without a WMM IE in the association was ACKed but not processed by the AP
  (it kept retransmitting M1).
- The PRF input is `label || 0x00 || data || counter` — the 0x00 separator
  matters; omitting it yields a wrong PTK and the AP rejects M2.
- The RSN IE echoed in M2 must be byte-identical to the association request's
  RSN IE (hostapd deauthenticates with reason 2 otherwise).
- `aes_key_unwrap` returns 0 on success; the plaintext length is `nlen-8`.

Known gap: the firmware-driven IQK (`H2C_PKT_IQK` 0x0E) is issued and polled but
returns `rpt_cip=00` instead of `0xAA`. rtw88 triggers it inside
`rtw8822c_rfk_handshake()`, which uses the *register* H2C mailbox
(HMEBOX0..3/REG_HMETFR) for `H2C_CMD_WIFI_CALIBRATION`, not the queue path
implemented here. RX/TX and scanning work without it (32 APs, probe responses),
so it is left as a documented gap.

**Porting trap**: `rtw8822c.c` redefines a batch of `WLAN_*` constants that
`mac.h` also defines with *different* values — PIFS `0x1C` vs `0x19`,
RXFLTMAP1 `0xFFFF` vs `0x0FFF`, MAX_AGG/RTS_MAX_AGG `0x3f` vs `0x20`,
PRE_TXCNT_TIME_TH `0x1E0` vs `0x1E4`, SIFS CCK_TRX `0x0A` vs `0x10`. Taking them
from the wrong header compiles, boots and silently misconfigures the MAC, so the
constant set must be resolved with `rtw8822c.c` in scope first.

**Two C1 bring-up bugs found and fixed on the way** (both were fatal, not
cosmetic):

- `ORIN_C1_RESET_APB` was **121**, which is `TEGRA234_RESET_PEX0_CORE_0_APB`.
  The PEX0 APB resets start at 121 = core 0, so C1's APB stayed in reset and
  every appl register read took an EL3 RAS fault (`Error response from slave`
  at `0x141000d0`, core powered off). C1 is **122**.
- The Tegra194-style P2U lane tuning inherited from `bsp_pcie_cold_own()` is a
  no-op on Tegra234 (mainline has no clocks/resets/phy-ops for the `p2u` nodes)
  and its access to `p2u_hsio_3` faulted the same way. It is now gated per
  controller (`p2u_tune`): kept for C4/C7/C8 where it is known to work, skipped
  for C1.
- The C2HEVT capability request must be **pending before** the image boots:
  rtw88 writes `REG_C2HEVT = C2H_HW_FEATURE_DUMP` between MAC power-on and the
  download, and the CPU answers while it starts. Triggering it after the
  firmware is already running never answers (measured: the register keeps
  reading back 0xfd). Hence `bsp_wifi_hw_request()` / `bsp_wifi_hw_features()`.
- `rtw8822c_mac_init`'s fast-EDCA thresholds are all `0x06`
  (`FAST_EDCA_{VO,VI,BE,BK}_TH`); transcribing them by eye gave wrong values
  that still "worked", so the whole constant set is now extracted from the
  rtw88 headers rather than retyped.
- Measured: UEFI leaves **all** PCIe power domains off after ExitBootServices
  (`PCIEX1A/4BB/8B` report `state=0`), so there is no firmware link state to
  inherit; `bsp_pcie_inherit()` now asks BPMP for the domain state before it
  maps anything, and then lets a later process reuse a link an earlier one
  trained (probe → daemon without re-powering the slot).

Tools: `wifiprobe pg|bpmp|appl|applw|attach|dump|power|efuse|dbi|fw|feat|rx|all`
(one hardware layer per stage, so a fault names its cause; `feat` reads the
C2HEVT capability report, `rx` runs rings + MAC init + H2C + an RX drain) and
`wland /dev/wl0` (`state`, `scan`, `list`, `info`, `reg <hex>`, `efuse`). Neither is started by
`init`: the slot is owned exclusively, and until the data path exists `netd`
must not attach to `/dev/wl0`.

Firmware: `system/firmware/rtw8822c_fw.bin` (linux-firmware `rtw88/`, binary-only
under `LICENSE.realtek`) is installed to `/usr/lib/firmware/rtw88/`; the efi
packer needs it listed in `TASK_FILES` for RAMFS test images.

## Display hotplug (HPD)

Both Orin Nano (DP, displayId `0x100`) and Orin NX (HDMI/TMDS, displayId `0x200`)
now stay on the DCE modeset path in `fbdisplayd` (the loader no longer adopts
UEFI scan-out on NX) and poll HPD every second: disconnecting shuts the head
down, reconnecting re-reads EDID/DPCD and re-runs the modeset.  TMDS enables
HDMI before head shutdown, switches SOR0 to `SINGLE_TMDS_A` (`0x101`) and sends
an AVI InfoFrame via `SET_OD_PACKET`.  See `docs/display-hotplug.md`.

## Peripheral drivers (I2C / GPIO / SDHCI / USB)

All register layouts are from upstream Linux (`i2c-tegra.c`,
`gpio-tegra186.c`, `sdhci-tegra.c`, `xhci-tegra.c` / `xusb-tegra186.c`);
addresses/BPMP IDs in `include/orin_net.h`.  All are **build-verified,
hardware-unverified**, with bounded polls so a missing device never hangs.

- **I2C** (`bsp_i2c.c`, packet-mode PIO): gen1 `0x3160000` (module EEPROM
  `0x50`, carrier `0x57`), gen2 `0x0c240000` (INA3221 `0x40`).  `i2cd
  /dev/i2c0|/dev/i2c1` exposes read/write transfers; `orinmon` reads the
  INA3221 rails (VDD_IN / VDD_CPU_GPU_CV / VDD_SOC: mV/mA/mW, 5mΩ shunt) and
  dumps the module EEPROM.  The fan is a PWM fan (PWM3), not I2C.
- **GPIO / pinmux** (`bsp_gpio.c`): tegra186-style controller, main
  `0x2210000` + AON `0xc2f1000`, port->bank/port table from
  `tegra234_main_ports`.  `gpio_no = port_index*8+pin` (AON at +256); secure
  SCR access checked.  `gpiod /dev/gpio0` reads/writes/configs GPIOs and reads
  pinmux registers.  Pull is left as firmware set it (Tegra pull lives in
  pinmux).  SD card detect = G7 (`gpio_no` 55).
- **SDHCI microSD** (`bsp_sdmmc.c`): SDMMC1 `0x3400000`, BPMP clk 120 / tmclk
  219@12M / reset 82, Tegra vendor tap/trim + auto-cal, standard SDHCI PIO.
  Card init CMD0/8/ACMD41/2/3/9/7, legacy/HS 25MHz (no UHS/1.8V tuning),
  SDHC block addressing.  `bsp_sd_init_physical()` wires it as a libsd
  backend for a persistent rootfs; `sdprobe` reports capacity + MBR partitions.
- **USB xHCI** (`bsp_xusb.c`): Tegra XUSB bring-up only — BPMP powergate
  XUSBA/XUSBC + clocks, padctl USB2 host PHY (devkit hub on usb2-1), FPCI
  BAR0/BAR2, wait `USBSTS.CNR` clear; T234 Falcon uses IFR firmware (no
  xusb.bin).  `usbhostd /dev/usb0` brings the controller up and reports
  root-port PORTSC.  **The xHCI ring/endpoint driver + USB device classes
  (the shared/qcom xhci core + gui USB stack) are a follow-up** — the core is
  reusable (`xhci_init(cap_base)`), the Tegra-specific bring-up is done here.

## Test watchdog (TEST-ONLY, not for mainline)

A bring-up safety net: a hardware watchdog that resets the board if any stage
hangs. **Off by default** (`WATCHDOG_TEST=0`); the normal image is
watchdog-free. Build the test image with:

```sh
make -C machines/nvidia/orin.nano/efi WATCHDOG_TEST=1
```

Hardware: Tegra234 exposes an **ARM SBSA Generic Watchdog**
(`nvidia,tegra-wdt-t234`, control frame `0x2190000`, refresh frame
`0x2090000`; confirmed by NVIDIA). Driver `bsp_wdt.c` follows upstream
`sbsa_gwdt.c` (single-stage: WS0 ignored, WS1 resets at the programmed
timeout; `WOR = CNTFRQ/2 * timeout`, pet = write WRR).

Behaviour:
- The **loader** arms the watchdog (60s) right before the kernel jump
  (`-DORIN_WATCHDOG_TEST`), so a hang in kernel boot / early userspace — before
  the feeder starts — resets the board.
- **watchdogd** (`/dev/watchdog0`, started from the test init profile) takes
  over with a 30s timeout and pets every ~10s **only while the serial console
  (uartd `/dev/tty0`) is alive**. If the console/login subsystem dies, or the
  system hangs so the feeder loop stops, petting stops and the hardware resets
  the board. This is the "feed after serial login, reset on any failure"
  behaviour.

**Removal (after the port is done):** build with the default `WATCHDOG_TEST=0`
(the loader is always recompiled, so the flag takes effect without `clean`).
To delete the feature entirely: remove `system/drivers/watchdogd/`,
`system/libs/bsp/src/bsp_wdt.c` + its header/object entry, the
`ORIN_WATCHDOG_TEST` block in `efi/main.c`, the `WATCHDOG_TEST` logic in
`efi/Makefile`, the WDT whitelist lines in `kernel/bsp/hw_info_arch.c`, and the
WDT defines in `include/orin_net.h`. None of it is referenced by the normal
boot path.

**Hardware-unverified:** the SBSA reset path (WS1 → SoC reset) is confirmed by
NVIDIA to fire on a CPU hang, but has not run on this board. The forum also
notes the UEFI GenericWatchdogDxe did not reset on a null-write *exception*
(only on a hang) — for this test the feeder simply stops on any hang/crash, so
the watchdog fires; exception-handler behaviour should be checked on hardware.

## Layout

```
kernel/    BSP: start.c (16K boot tables), gic_v3.c, timer.c, irq.c, ipi.c,
           core.c (PSCI), sd.c (ramdisk block backend), hw_info_arch.c
           (bootinfo/memory map), dbg.c/uart.c (UARTC), early_vectors.S
efi/       BOOTAA64.EFI loader (main.c, efi.h, mkpefi.py) + image packaging
system/    minimal userland: libs/bsp (ramdisk sd + bootfs, bsp_bpmp IVC,
           bsp_pcie inherit/cold-own, bsp_eth RTL8168, bsp_i2c, bsp_gpio,
           bsp_sdmmc SDHCI, bsp_xusb bring-up), drivers/uartd (UARTC),
           net (/dev/eth0), pcied (C1 owner), i2cd, gpiod, usbhostd,
           tools orinmon (power/EEPROM) + sdprobe (microSD),
           etc (kernel.conf rootfs=sd, init.ramfs.rd)
include/   qcom8gen3_platform.h (shared boot hand-off layout, reused verbatim),
           machine_conf.h (INIT_DRIVER_DIR), orin_net.h (PCIe/BPMP/I2C/GPIO/
           SDMMC/XUSB address + ID map)
```

Shared-tree changes for this port (all gated by `ORIN_BOARD` /
`__has_include`): `boot.S`/`system.S` core-id hooks, init's
`INIT_DRIVER_DIR` (defaults to "8gen3" elsewhere).