# Apple M4 Mac mini (Mac16,10 / J773g / T8132) EwokOS Baseline

> Language: **English** | [中文](README.zh.md)

This directory is the baseline EwokOS port to the Apple M4 Mac mini. The target is a 10-core M4 (4P + 6E) with 16 GiB of memory and a 256 GB-class NVMe drive. The system boots from a UEFI loader on the ESP; a minimal bootstrap initramfs mounts the NVMe ext3 persistent rootfs, then the full desktop and services start from the persistent root.

## Documentation

- [docs/partition-layout.md](docs/partition-layout.md): partition layout, 8 GiB rootfs partition creation and ext3 parameters.
- [docs/bootloader-install.md](docs/bootloader-install.md): direct m1n1 installation (no Linux) flow (including default startup-disk icon and m1n1 white Ewok logo branding).
- [docs/macos-install.md](docs/macos-install.md): standalone build from macOS, rootfs image creation, partition writing, ESP deployment and boot verification.
- [docs/firmware.md](docs/firmware.md): obtaining Wi-Fi/Bluetooth/AVD firmware from macOS restore images and the target's FactoryData into the local `firmware/` directory (not committed).
- [docs/driver-progress.md](docs/driver-progress.md): on-device verification progress and remaining items per driver/subsystem.

## Directory Layout

`apple/m4` is the SoC-family shared tree; this directory (`skus/macmini`) is the Mac mini SKU's build entry and board-level differences:

```text
../../ (apple/m4 family shared tree)
  include/    shared platform headers apple_m4_platform.h / m4_pgl.h
  efi/        UEFI loader and bootstrap build (parameterized by SKU=macmini)
                main.c      -> BOOTAA64.EFI
                Makefile    -> KERNEL.BIN + 16 MiB INITRAMFS.IMG
  kernel/     EwokOS kernel (10-core SMP, 16K pages by default)
  system/     shared driver/library source pool (no Makefile; build entries live in the SKU dirs)
../sku.mk     SKU resolution fragment: SKU= (or HW=) selects the SKU and includes its make.inc
This directory (skus/macmini)
  Makefile    system build entry: basic / desktop / kernel / efi
  drivers/    board-level driver sources that differ from the shared pool (displayd/powerd/wlan/...)
  libs/       kuda / m4pglc board backends
  bin/        board-level overrides of shared sources
  etc/        boot profiles, kernel.conf, desktop configuration
  docs/       baseline docs (partitions, second-stage boot install, macOS install, firmware, driver progress)
  tools/m1n1-install/  direct m1n1 install, recovery, icon/logo tools
```

## Boot Chain

1. The Apple Silicon firmware environment loads `/EFI/BOOT/BOOTAA64.EFI` from the ESP.
2. `BOOTAA64.EFI` loads `/EFI/EWOKOS/KERNEL.BIN` and `/EFI/EWOKOS/INITRAMFS.IMG` directly by default and jumps to the kernel; the 60-second WD1 guard armed by the boot chain stays armed and is fed continuously by `powerd` (the loader itself only programs WD1 for a forced reset on fatal errors).
3. `INITRAMFS.IMG` contains only the minimal bootstrap: it reads `rootfs = nvme` from `/etc/kernel/kernel.conf`, starts `timerd`, `ramfsd /tmp`, `sessiond` and the rescue terminal `ttyd`, then `sdfsd -n /` mounts the NVMe ext3 partition and `switchroot`s.
4. The persistent rootfs's `/etc/init.rd` starts networking, audio, video decode, GPU/display, USB/Bluetooth, power management, fonts and the X desktop.

The full rootfs and the bootstrap image are strictly separated: the bootstrap carries about 20 boot files, while the persistent rootfs holds all services and desktop applications. The persistent rootfs must contain a mode-1777 `/tmp` directory (`make -C hardwares/apple/m4/skus/macmini desktop` creates it automatically).

## Building (macOS)

Prerequisites:

```bash
git submodule update --init hardwares projects
xcode-select --install
brew install --cask gcc-aarch64-embedded
brew install e2fsprogs e2tools
export PATH="/opt/homebrew/opt/e2fsprogs/sbin:$PATH"
```

`gcc-aarch64-embedded` provides `aarch64-none-elf-gcc` / `aarch64-none-elf-ld` / `aarch64-none-elf-objcopy`; `e2fsprogs` and `e2tools` provide `mke2fs`/`debugfs`/`e2fsck`/`e2cp`. Before the first build, prepare `hardwares/apple/m4/firmware/macmini/` per [docs/firmware.md](docs/firmware.md) (git-ignored).

```bash
make -C hardwares/apple/m4/skus/macmini kernel -j"$(sysctl -n hw.ncpu)"
make -C hardwares/apple/m4/skus/macmini desktop_sys -j1
make -C projects/opengl HW=macmini.m4 ARCH=aarch64 -j1
make -C projects/imgui HW=macmini.m4 ARCH=aarch64 -j1
make -C hardwares/apple/m4/skus/macmini desktop -j1
make -C hardwares/apple/m4/skus/macmini efi
```

`projects/opengl` and `projects/imgui` must be built before the 3D-demo phase of the system `desktop` target so that `libEGL.a`, `libGLESv2.a` and `libimgui_gles.a` are installed.

Artifacts:

- `hardwares/apple/m4/skus/macmini/build/efi/BOOTAA64.EFI`: UEFI loader;
- `hardwares/apple/m4/skus/macmini/build/efi/KERNEL.BIN`: EwokOS kernel;
- `hardwares/apple/m4/skus/macmini/build/efi/INITRAMFS.IMG`: 16 MiB ext3 minimal bootstrap;
- `hardwares/apple/m4/skus/macmini/build_aarch64/`: the full persistent rootfs directory tree.

## Installation and Usage

See [docs/macos-install.md](docs/macos-install.md) for installation steps. After installation, rebooting enters EwokOS by default with no extra boot flags; to enter macOS, pick macOS in the startup disk selector at boot.

WiFi credentials never enter the repository: `system/drivers/wlan/network.json` stays an empty template, injected locally by the deployer.