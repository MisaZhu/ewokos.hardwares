# EwokOS on AMD Strix Halo (x86-64)

> Language: **English** | [中文](README.zh.md)

Port to the AMD Ryzen AI Max+ 395 / Radeon 8060S (gfx1151) platform. The system
supports both UEFI and Legacy BIOS boot paths; real hardware defaults to
UEFI + an ext3 root partition, and QEMU covers both `-M pc` and `-M q35`
machine types.

- For the full build, disk-imaging, boot and LLM benchmark walkthrough, see
  [docs/benchmark/strix-halo-step-by-step.md](../../../docs/benchmark/strix-halo-step-by-step.md)
  ([中文](../../../docs/benchmark/strix-halo-step-by-step.zh.md)).
- Board-level driver defects and debugging notes live in `docs/`.

## Hardware

| Component | Model / Interface |
|---|---|
| SoC | AMD Ryzen AI Max+ 395, x86-64, multi-core SMP |
| GPU | Radeon 8060S, GC 11.5.1 / gfx1151, 40 CU, LPDDR5X unified memory |
| NPU | XDNA2, `1022:17f0`, MES/mailbox queues |
| Storage | NVMe (root partition p2 ext3); also SDHCI/RTS525A card reader |
| Network | RTL8125 2.5GbE + AQC113 10GbE; MT7925 Wi-Fi/BT |
| Display | DCN35, GOP framebuffer, 4K scan-out |
| Input | USB HID keyboard/mouse (xHCI/UHCI) |
| Firmware | UEFI (default) or Legacy BIOS |

## Directory layout

```text
build.sh              Board build entry: kernel / system / projects
kernel/               EwokOS kernel
  bsp/                x86-64 bring-up, ACPI/IOAPIC/IOMMU/MSI-X, UART/VGA, storage
  boot/               BIOS and UEFI loaders, image layout
  scripts/            QEMU/real-hardware regression and host-side unit tests
  config.mk           Kernel configuration
system/               Board userspace and drivers
  libs/bsp/           Board BSP: PCIe, NVMe/AHCI, xHCI, NICs, Wi-Fi/BT,
                      DCN display, gfx1151 compute/G2D/G3D, NPU, audio
  libs/kuda/          KUDA BSP backends for gfx1151 (exclusive + g2dd
                      transport) and op-image build entry
  libs/gfx1151compiler/ Precompiled gfx1151 backend for portablegl
  drivers/            Board daemons and diagnostics (display, net, nvme, wlan,
                      bt, gpuinfo, tempinfo, etc.)
  etc/                basic / gui / network / xwin profiles and kernel.conf
  build_x86/          final staging (packaging and deployment pick from here)
include/              Platform headers (ACPI/IOMMU/MSI-X/bootinfo)
firmware/             GPU/NIC/Bluetooth firmware placement
tools/                Disk imaging, ESP/GRUB install, initramfs, watchdog and image tools
docs/                 Board design, debugging and delta notes
```

GPU op images come from the shared `projects/kuda` source tree; as with 8gen3
and Orin Nano, the board directory only keeps this platform's BSP backend,
tests and image build rules.

## Boot chain

### UEFI (default)

```text
UEFI -> \EFI\ewokos\BOOTX64.EFI
     -> loads KERNEL.ELF and ROOTFS.IMG from the same directory
     -> jumps into the kernel after ExitBootServices
     -> /sbin/init mounts the bootstrap rootfs
     -> selects the NVMe root partition per kernel.conf and switchroot
     -> full /etc/init.rd starts logd/display/network/sshd
```

`ROOTFS.IMG` can be either the 16MB bootstrap initramfs or a full in-memory
rootfs; the mode is determined by the image content, the kernel does not
distinguish them.

### Legacy BIOS

The MBR boot sector loads the raw kernel image and jumps into long mode; the
root filesystem is still provided by a disk partition. The BIOS path mainly
serves compatibility and QEMU regression.

## Building

The build runs natively on an x86-64 Linux host. The system compiler
predefines macros such as `__linux__`; `build.sh` undefines them uniformly so
the code takes the EwokOS branches instead of the Linux ones.

```bash
cd hardwares/amd/strix.halo

./build.sh kernel            # -> kernel/kernel.elf, kernel/kernel.img
./build.sh system            # -> system/build_x86/ full rootfs
./build.sh projects          # kuda core libs + llm (optional, needed for LLM use cases)
./build.sh tools             # tco-guard and other board test tools (optional)
./build.sh system final      # merge projects artifacts into the final rootfs
make -C system initramfs     # -> system/initramfs.img (16MB bootstrap)
```

Common variants:

```bash
./build.sh system basic      # console profile
./build.sh system sd ROOTFS_MB=256   # -> system/root_x86.img
./build.sh system clean      # clean userspace artifacts
```

### GPU op image

The `all` target of `system/libs/kuda/Makefile` produces:

```text
system/build_x86/strix.halo/rootfs/lib/kuda/ops.gfx1151   # build staging
system/build_x86/lib/kuda/ops.gfx1151                     # deployable after final
```

The rule prefers regenerating from `projects/kuda/scripts/ops_all.cu` with
`projects/kudacc/bin/kudacc`; when the build machine has no kudacc, it
installs the precompiled `projects/kuda/cubin/ops.gfx1151` image and prints
the provenance. To generate it separately:

```bash
make -C projects/kudacc
make -C hardwares/amd/strix.halo/system/libs/kuda image \
     KUDACC=$PWD/projects/kudacc/bin/kudacc
```

The image should be byte-for-byte identical to
`projects/kuda/cubin/ops.gfx1151`; on a mismatch, first check the compile
switches of `ops_all.cu` (`KUDACC_AMDGPU`) and the kudacc version.

### KUDA compute with the GUI live (g2dd transport)

The native `llm`/kudacc path opens the GPU exclusively. For framework
stacks (PyTorch/vLLM/SGLang) on a GUI-enabled board, `libs/kuda` also
builds a **g2dd-transport backend** (`make KUDA_BACKEND=backend_g2d`,
`src/backend_g2d.c`): KUDA rides the daemon's CL channel via the
`G2D_DEV_CNTL_CL_DISPATCH_KARG` verb instead of re-initializing the
hardware, so compute and rendering share the MES queue g2dd owns from
boot. `kuMemAlloc` returns client VAs into the kernel's sys_dma pool
(`dma_alloc`: physically contiguous NOCACHE runs from general RAM within
kernel.conf `contig_phy_range`, not the 1GB shm window — so device memory
scales with board RAM for large models); the backend translates them
to physical addresses before dispatch (the daemon maps physical
bases into the GART). Fence waits park on the timer, so an idle daemon
costs ~0% CPU. MES accepts one queue setup per boot — swapping the g2dd
binary requires a reboot, not a hot restart.

Verified on the board with the GUI live: torch matmul exact
(ones(256)² = 256), and the SGLang subset's 39-case suite passes in
0.94 s on the real GPU while g2dd idles at 0% CPU.

## Deployment and boot

The board image consists of three parts:

| File | Target location | Notes |
|---|---|---|
| `kernel/kernel.elf` | ESP `/EFI/ewokos/KERNEL.ELF` | shared by UEFI/GRUB |
| `system/initramfs.img` | ESP `/EFI/ewokos/ROOTFS.IMG` | bootstrap root |
| `system/root_x86.img` | root partition p2 (ext3) | persistent rootfs |

`tools/install-grub.sh` and `tools/install-esp.sh` provide reference install
flows; you can also copy the files above directly onto an existing ESP and
root partition. Verify after deployment:

```bash
sha256sum kernel/kernel.elf system/initramfs.img system/root_x86.img
```

After boot, the platform console should show:

```text
kuda: gfx1151 probe rc=0
```

On machines without a serial port, watch kernel logs via the GOP/VGA console;
once the full system is up, run `gpuinfo -L` and `gpuinfo -M` to check display
and GPU status.

### QEMU regression

```bash
cd kernel
make run            # BIOS, -M pc
make run-uefi       # UEFI, -M pc
make run-q35        # BIOS, -M q35
make run-uefi-q35   # UEFI, -M q35
make run-xhci       # xHCI keyboard/mouse
```

## GPU and LLM

Compute path:

```text
llm / kuda test programs
  -> libkuda (shared projects core)
  -> libkudabsp (board gfx1151 backend)
  -> libbsp: PSP/MES cold boot, compute HQD, GART, fence
  -> gfx1151 machine code (ops.gfx1151, generated by kudacc)
```

Op test:

```bash
/bin/kuda_op_check /lib/kuda/ops.gfx1151
```

LLM decoding (place the model file at the rootfs root):

```bash
/bin/llm --raw /llama.gguf --prompt France --tokens 32 --ctx 128 \
         --cubin /lib/kuda/ops.gfx1151
```

`--prof` synchronizes per launch and prints per-category timings; it is meant
for pinpointing a single kernel, and its absolute values must not be compared
directly against non-prof runs.

## Performance baseline

Llama-3.2-1B-Instruct Q4_K_M, `--raw --tokens 32 --ctx 128`, measured on
real hardware with the default 64 KiB GART fragments:

| Metric | Value |
|---|---|
| decode | 154 tok/s (771 ms / 120 tokens) |
| pure copy bandwidth | 195.6 GB/s |
| GART fragment | 64 KiB (`GART_FRAG=4`, default) |
| 4 KiB comparison | 82 tok/s (`GART_FRAG=0`) |
| 2 MiB comparison | 140-150 tok/s (`GART_FRAG=9`) |

The 1 GiB GART aperture keeps ~0.74 GiB of weights resident, while 64 KiB
fragments keep the weight translations inside the L1 TLB. Fused Q4K merges
q/k/v and gate/up into a single launch, dropping q4k calls from 3168 to 1888.
The earlier 512 MiB aperture baseline was ~70.5 tok/s.

Kernels are submitted one at a time, each one only after the previous
dispatch has retired, but the CPU writes the next submission while the GPU
runs the current one. A launch measured 14.1 us with a full CPU round trip
against 8.8 us of GPU-side dispatch, so overlapping that work takes decode
from 117 to 154 tok/s. Decode varies by a few percent from run to run with the
board's clock state; 2 MiB fragments land in the same band.

## Known limits

- Only one GPU cold initialization per boot; re-running the MES cold boot
  within the same system session fails, so reboot between test configurations.
- GART uses 64 KiB fragments by default with a 1 GiB capacity; `GART_FRAG=0`
  restores 4 KiB mappings, and `GART_FRAG=9` selects 2 MiB fragments. Beyond
  the capacity the mapping function evicts unreferenced entries.
- Display/G3D only covers the ported portablegl backend; the general GLSL
  geometry and texture pipelines are not finished.
- NPU mailbox and context-configuration forensics are done; general inference
  execution is not yet wired up.
- Machines without a serial port must rely on GOP/VGA and persistent logs to
  locate early-boot issues.

## Related documents

- [Step by step (English)](../../../docs/benchmark/strix-halo-step-by-step.md)
- [Step by step (中文)](../../../docs/benchmark/strix-halo-step-by-step.zh.md)
- [Board-level change delta](docs/ewokos-main-tree-changes.patch)