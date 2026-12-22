# EwokOS on NVIDIA Jetson Orin NX 16GB (Tegra234)

Port of `nvidia/orin.nano` to the Jetson Orin NX 16GB module (p3767-0000,
8x Cortex-A78AE) on an HDMI carrier board. It differs from orin.nano in three
places, and each one lives in this directory:

- **CPU topology**: 8 cores in cluster1 and cluster2, no cluster0, and the
  boot core is 0x10000 (`kernel/bsp`).
- **Display**: the loader hands the kernel the HDMI scan-out that UEFI
  already drives, and no DCE modeset runs (`efi/main.c`,
  `system/drivers/fbdisplayd`, `system/libs/bsp/src/bsp_g2d.c`).
- **Boot ramfs**: an image larger than the ESP can be read from raw NVMe
  extents (`efi/main.c`, `\orin\RDNVME.MAP`).

The user space is orin.nano's. The system build runs with `HW=orin.nano`, so
drivers install under `/drivers/orin.nano/` and the projects (llm, kuda,
colorglass, vulkan) take their orin.nano GPU paths unchanged. Everything else
is built and copied from `../orin.nano`: the GA10B, kuda and nvcompiler
libraries, the other drivers, `etc/` (kernel.conf, init scripts) and the VIC
firmware.

## Differences from orin.nano

| Item | orin.nano | orin.nx |
| --- | --- | --- |
| Cores | 6, MPIDR {0x0, 0x100, 0x200, 0x300, 0x10200, 0x10300} | 8, MPIDR {0x10000..0x10300, 0x20000..0x20300} |
| Boot core | 0x0 | 0x10000 (Linux dmesg "Booting Linux on physical CPU 0x0000010000") |
| Display | DCE DP modeset onto a loader-reserved 4K FB | UEFI HDMI scan-out adopted as is (1920x1080, pitch 8192, BGRX) |
| UEFI pointer check | below 0x300000000 | below RAM base + 64GB (the 16GB module places the FB at 0x47de00000) |
| Boot ramfs | ESP `\orin\INITRAMFS.IMG[.LZ4]` | NVMe extents from `\orin\RDNVME.MAP` first, then the ESP image |
| VIC 2D to scan-out | on | probed on the first push; when VIC writes do not land, displayd's CPU flush owns the scan-out |

The kernel keeps orin.nano's 8GB `ORIN_USABLE_LIMIT`. The shared `kernel.conf`
keeps `cores = 8`; the loader's DTB core table and the kernel's
`get_cpu_cores()` clamp it to the real board (8 on Orin NX, 6 on Orin Nano).

## Build

Requires the `aarch64-none-elf` toolchain (GCC 14.3 tested), python3,
e2fsprogs (`mke2fs`) and e2tools (`e2cp`/`e2mkdir` for `system sd`). The efi recipe uses BSD `sed -i ''`, as orin.nano does; on
GNU/Linux, run it with a `sed` wrapper in PATH that drops the empty `-i`
suffix.

```sh
make -C hardwares/nvidia/orin.nx/kernel                  # kernel.bin (dynamic 6/8 cores)
make -C hardwares/nvidia/orin.nx/system x                # X desktop rootfs, HW=orin.nano
make -C hardwares/nvidia/orin.nx/system sd               # root_aarch64.img (USB ext3 rootfs)
make -C hardwares/nvidia/orin.nx/efi SELF_ROOT=0         # bootstrap initramfs, rootfs=usb
```

`make -C hardwares/nvidia/orin.nx/efi X=1` is an optional self-root (RAMFS-only)
test image and is not part of the persistent-rootfs workflow.

`GPU_FW_DIR` is the `lib/firmware/nvidia/ga10b` directory from the L4T BSP
rootfs (nvidia-l4t-firmware); it is packed under `/fs/nvidia/ga10b`.

orin.nano and orin.nx share the SDK staging dir
`system/build_aarch64/orin.nano`. Remove it before switching between the two
machines.

## Deploy

Copy to the FAT32 ESP and boot the entry from the UEFI boot menu (or set it as
a one-shot `BootNext` from Linux with `efibootmgr -n`):

```
EFI/BOOT/BOOTAA64.EFI     <- efi/BOOTAA64.EFI
EFI/ewokos/BOOTAA64.EFI   <- efi/BOOTAA64.EFI   (optional named boot entry)
orin/KERNEL.BIN           <- efi/kernel.bin
orin/INITRAMFS.IMG.LZ4    <- efi/initramfs.img.lz4
```

UEFI boot priority must put the local USB/removable device ahead of PXE when
using the card/stick; if PXE is selected first the loader reports
`[uefi] boot source=net` and fetches the PXE copy instead.

### USB persistent rootfs

The system build stages `etc/kernel/kernel.conf` with `rootfs = usb`
(`ROOTFS_POLICY ?= usb`; override with `auto`, `sd` or `nvme`).  Packing
with `SELF_ROOT=0` keeps that policy instead of forcing self-root; init then
starts `usbhostd`, probes `sdfsd -u /dev/usb0 /`, switchroots and runs the
persistent root's `/etc/init.rd` (`make basic` = serial console, `make gui` =
framebuffer console, `make x` = xwin desktop).

USB stick layout (MBR; the ext3 rootfs must be the last partition with a
non-zero start sector, the boot firmware finds the ESP by its FAT32 type):

```
partition 1  FAT32 ESP (ef, bootable)   EFI/BOOT/BOOTAA64.EFI, orin/KERNEL.BIN, orin/INITRAMFS.IMG.LZ4
partition 2  ext3 (83, last slot)       root_aarch64.img from `make sd`
```

```sh
make -C hardwares/nvidia/orin.nx/system x        # or gui / basic
make -C hardwares/nvidia/orin.nx/system sd       # -> root_aarch64.img (512MB, /boot included)
make -C hardwares/nvidia/orin.nx/efi SELF_ROOT=0 # bootstrap initramfs with rootfs=usb
```

Write `root_aarch64.img` to partition 2 (or `mkfs.ext3` the partition and copy
the staged `system/build_aarch64/` tree, creating `/boot`) and copy the ESP
files from `efi/`.  While probing the USB rootfs, init keeps usbhostd's MSC
automount disabled so a FAT32 mount daemon cannot contend for the shared MSC
transport; automount is re-enabled after switchroot when the USB disk is not
the root.  The initramfs needs `sdfsd`, `usbhostd` and `switchroot`, all of
which are in the default bootstrap file list.

**Board verification (2026-12-22, Orin Nano devkit 6-core / 7861MB, dynamic
board match):** an 8GB SD card written with this layout and read through a
USB2 HS card reader (`14cd:1212`) booted successfully:

```
[uefi] boot source=usb
[uefi] boot ramfs 32 MB @...
usbhostd: dev=1 vid=14cd pid=1212 class=00 mps0=64 speed=2 depth=1
usbhostd: msc claimed dev=1
sdfsd: usb rootfs partition lba=1064960
init: rootfs selected=usb bootnet=0
fbdisplayd: DCE bring-up r=0
fbdisplayd: scan-out window 1920x1080 inside 3840x2160 fb (pitch 15360)
```

The xwin desktop came up on the DCE scan-out and USB HID input enumerated
behind the hub.  Note: the aigo U330 USB3 stick does **not** work on this
USB2-only mainline path — after its hub-port reset the device drops off the
bus during descriptor fetch (the port returns `0100 change=0001`); the
USB2 HS card reader works reliably.  Use a USB2-capable stick or the card
reader as the rootfs medium.

### Boot ramfs from NVMe

`\orin\RDNVME.MAP` lists the byte ranges that an ext3 image occupies on the
whole NVMe disk. The image is an ordinary file on the Linux rootfs, located
with `filefrag`. Layout (little-endian):

```
char     magic[8] = "EWKRDMAP"
uint64_t total        image bytes (multiple of 8)
uint64_t sum          64-bit word sum of the image
uint64_t disk_bytes   size of the NVMe disk the extents refer to
uint32_t count        number of extents
uint32_t pad
struct { uint64_t off, len; } extents[count]   disk byte offset, length
```

The loader reads the extents through UEFI Block I/O on the NVMe disk of that
size, then checks the word sum and the ext superblock magic. On any mismatch
it falls back to the ESP image. A 960MB image (model included) loads in under
one second.

## Serial console

Debug UART (UARTC), 115200 8N1, as on orin.nano. Login: `root` / `root`.
Serial input to uartd is dropped when sent quickly; type at a normal pace.

## Verification status (Orin NX 16GB, L4T R36.4.4 UEFI, 2026-12-07)

| Item | Result |
| --- | --- |
| Boot | `orin: ... cores=8`, `gic boot-core=0 gicr=8/8 spi-aff=0x10000`; X desktop on HDMI, `[uefi] provider scan-out fb adopted 1920x1080` |
| GA10B | `orin g3d: GA10B bring-up OK` |
| `llm --selftest /fs/kuda` | 504 PASS / 0 FAIL, every load on GA10B |
| `ga10bd --hw compute` | `vadd PASS (1024 elements, 4 blocks x 256 threads)` |
| colorglass | `ga10b: kernel pgl_cs`, 86-87 FPS at 1920x1080 full screen, 6% CPU |
| `/bin/llm /models/llama.gguf --cubin /lib/kuda/ops.q8b --ctx 512` | Llama-3.2-1B Q4_K_M decode 98-102 tok/s on GA10B, model load about 4 min |

Rebuilt on this tree and booted again on 2026-12-08: the 960MB ramfs was read
from NVMe extents (`checksum ok`), `GA10B bring-up OK`, and the same llm
command answered three turns at 100-104 tok/s on GA10B.

Known issues:

- Some boots find no GOP (`provider fb: no gop`, `connect-all: gop still
  missing`) and come up headless; seen after a power cycle and once after a
  Linux warm reboot.
- The loader tries the network (PXE) before the ESP, as orin.nano does.
  With no network, the kernel lookup spends about 1 min 45 s on the network
  paths before it falls back to `\orin\KERNEL.BIN`.
- VIC writes to the UEFI scan-out return success but do not land, so
  fbdisplayd copies each full frame on the CPU (about 86% CPU).
- After about 3 hours idle at the shell, the serial console stopped
  responding.
- Orin NX 8GB (6 cores, DS-10712-001 v1.7 p8) is untested.

## Layout

```
kernel/    orin.nano's BSP with the Orin NX MPIDR table (hw_arch.h,
           gic_v3.c, early_vectors.S, core.c)
efi/       loader: UEFI HDMI scan-out handoff, RDNVME.MAP NVMe ramfs,
           image packaging (driver paths /drivers/orin.nano/)
system/    Makefile/make.inc (HW=orin.nano), libs/bsp (bsp_g2d scan-out
           probe), drivers/fbdisplayd (UEFI scan-out, no DCE); the rest is
           built from ../orin.nano/system
include/   machine headers, same as orin.nano
```
