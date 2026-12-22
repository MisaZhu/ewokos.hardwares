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

Requires the `aarch64-none-elf` toolchain, python3,
e2fsprogs (`mke2fs`) and e2tools (`e2cp`/`e2mkdir` for `system sd`). The efi recipe uses BSD `sed -i ''`, as orin.nano does; on
GNU/Linux, run it with a `sed` wrapper in PATH that drops the empty `-i`
suffix.

```sh
make -C hardwares/nvidia/orin.nx/kernel                  # kernel.bin (dynamic 6/8 cores)
make -C hardwares/nvidia/orin.nx/system x                # X desktop rootfs, HW=orin.nano
make -C hardwares/nvidia/orin.nx/system sd               # root_aarch64.img (ext3 rootfs image)
make -C hardwares/nvidia/orin.nx/efi SELF_ROOT=0         # bootstrap initramfs, rootfs=auto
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

Select the local USB/removable boot entry in UEFI; if network boot is selected
first, the loader fetches the network image instead.

### External persistent rootfs (USB / SD)

The system build stages `etc/kernel/kernel.conf` with `rootfs = auto`
(`ROOTFS_POLICY ?= auto`; override with `usb`, `sd` or `nvme`).  Packing
with `SELF_ROOT=0` keeps that policy instead of forcing self-root; init then
tries the boot medium's backend first (USB or onboard SD), switchroots and
runs the persistent root's `/etc/init.rd` (`make basic` = serial console,
`make gui` = framebuffer console, `make x` = xwin desktop).

Card/stick layout (MBR; the ext3 rootfs must be the last partition with a
non-zero start sector, the boot firmware finds the ESP by its FAT32 type):

```
partition 1  FAT32 ESP (ef, bootable)   EFI/BOOT/BOOTAA64.EFI, orin/KERNEL.BIN, orin/INITRAMFS.IMG.LZ4
partition 2  ext3 (83, last slot)       root_aarch64.img from `make sd`
```

```sh
make -C hardwares/nvidia/orin.nx/system x        # or gui / basic
make -C hardwares/nvidia/orin.nx/system sd       # -> root_aarch64.img (512MB, /boot included)
make -C hardwares/nvidia/orin.nx/efi SELF_ROOT=0 # bootstrap initramfs with rootfs=auto
```

Write `root_aarch64.img` to partition 2 (or `mkfs.ext3` the partition and copy
the staged `system/build_aarch64/` tree, creating `/boot`) and copy the ESP
files from `efi/`.  The same layout works from a USB reader or the onboard SD
slot.  While probing a USB rootfs, init keeps usbhostd's MSC automount disabled
so a FAT32 mount daemon cannot contend for the shared MSC transport; automount
is re-enabled after switchroot for a non-USB root.  The initramfs needs
`sdfsd`, `usbhostd` and `switchroot`, all of which are in the default bootstrap
file list.

With `rootfs = auto`, the loader selects the boot medium (`boot source=usb` or
`boot source=sd`), init mounts the ext3 rootfs partition (`selected=usb` or
`selected=sd`) and switchroots into it. The xwin desktop and input stack then
come up from the persistent root.

Use USB media that enumerates reliably on the USB2 root-port path. If a device
drops off during descriptor fetch after the hub-port reset, use another USB2
medium.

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
it falls back to the ESP image.

## Serial console

Debug UART (UARTC), 115200 8N1. Login: `root` / `root`.
Serial input to uartd is dropped when sent quickly; type at a normal pace.

## Notes

- UEFI must provide a GOP for the display path; otherwise the boot comes up
  headless.
- The loader tries network boot before the ESP; with no network it can spend
  time on network paths before falling back to `\orin\KERNEL.BIN`.
- VIC writes to the UEFI scan-out return success but do not land, so
  fbdisplayd copies each full frame on the CPU.
- Serial console input should be paced; long lines may be dropped.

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
