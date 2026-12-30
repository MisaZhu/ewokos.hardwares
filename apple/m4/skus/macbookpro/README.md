# Apple M4 MacBook Pro (14-inch, Mac16,1 / J604AP / T8132) EwokOS Port

> Language: **English** | [中文](README.zh.md)

This directory is the board-level EwokOS port to the Apple M4 MacBook Pro (14-inch, 2024, `Mac16,1` / `J604AP` / `T8132`) — the MacBook Pro SKU under the `hardwares/apple/m4` SoC-family shared tree (kernel, EFI loader and identical drivers/libraries shared with the Mac mini).

## Status

The initial board port, the direct-m1n1 boot chain, rootfs/ESP deployment and the display fallback fixes are all complete; the target boots into EwokOS. The built-in panel currently enters the native panel path by taking over the live DCP session left by iBoot (3024×1964@120Hz, 74-row notch visible-area offset); when DCP is unavailable it falls back to the U-Boot/iBoot firmware framebuffer (GOP pixel-format conversion and 28 MiB framebuffer mapping supported). The built-in keyboard and trackpad attach to the HID input stack through `mtphid` (DockChannel MTP + AppleHIDTransport FIFO), with keyboard descriptor Report-ID parsing, Force Touch actuator device-controlled mode/intensity/waveform, touchpad size and tool-resolution queries, Linux magicmouse-mtp-style stateful palm filtering, physical left/right/middle buttons, HID mapping and two-finger horizontal/vertical scrolling, three-finger middle-click gesture, plus physical-click debounce, fast-click and keyboard long-press threshold corrections; the Mac mini baseline's AGX/G2D/G3D/NVMe optimizations are synced. The J604 built-in panel DCP (including the 74-row notch visible-area offset, PMGR/PS_PROT/PMC maintenance and software-dimming persistence), external USB-C DP/HDMI topology (including AOP GPIO41 HDMI HPD, DCP RTKit stale-message tolerance, external display sleep/wake and external DP audio OSSerialize element negotiation), six-amplifier audio (including AP GPIO15 SDZ, per-amp TDM slot mapping, ADT `amp-tx-zd-config` SDOUT idle-slot configuration, DP audio sleep-stop/wake-reopen), dual SPMI USB-PD (including MagSafe 3 hpm5 init/probe), three USB-C host controllers, SMC battery state and the J604 93-rail power tree, keyboard backlight PWM, and the GL9755 SD card reader (including SDHCI clock-divider fix, 4-bit/high-speed, UHS SDR50/SDR104 1.8V, CMD19 tuning/periodic retuning, dart-apcie2 SDMA/PIO fallback and failure retry) have been added per the device tree. SMC battery/AC plug events (`ac=1→0→1`, full charge `BSFC=1 charging=0`), MagSafe 3 power contracts, lid open/close and power-key short-press display sleep/wake fan-out, plus `devcmd /dev/power0 shutdown` and 3-second power-key long-press fast shutdown (SMC `MBSE=offw/off1` + SPMI PMU `boot_stage=0`/`shutdown_flag bit3`) are verified on device. Built-in panel sleep uses an `xserverd` black frame plus keyboard-backlight/trackpad peripheral sleep fan-out, keeping the live DCP session instead of calling `IBOOT_SET_POWER(false)`, which crashes J604 firmware. Hardware-level system deep sleep/wake, hardware panel backlight, SD power-reset timing on-device verification, and optional HPAI internal-mic capture (`/tmp/m4soundd.caproute=intmic`, with the screen privacy indicator dot) are wired in but await on-device verification; camera/ISP, Touch ID and similar remain for later.

## Target Parameters

| Item | Parameter |
|---|---|
| Model identifier | `Mac16,1`, board identifier `J604AP` / `target-type = J604`, `board-id = 0x22`, ADT compatible `apple,j604` |
| SoC | Apple M4 (T8132), 10 cores: 4 performance + 6 efficiency |
| Memory | 16 GiB baseline build (larger memory configurations need kernel constant adjustments) |
| Storage | built-in NVMe (Apple ANS2), 500.3 GB class, 4Kn (4096 B logical blocks) |
| Display | 14.2" Liquid Retina XDR (3024×1964) + HDMI + Thunderbolt DP; built-in panel DCP 3024×1964@120Hz works (74-row notch offset), firmware framebuffer fallback on failure; external DP/HDMI topology wired in |
| Wireless | Wi-Fi 6E + BT 5.3, BCM4388C2 `guam` module; Wi-Fi uses `guam` firmware, Bluetooth supports `guam-a`/`guam-u` dual-module fallback |
| Ports | 3× Thunderbolt 4 (USB-C), MagSafe 3, HDMI, 3.5 mm, SDXC; no built-in Ethernet |
| Input | built-in backlit keyboard, Force Touch trackpad; `mtphid` attaches via DockChannel MTP to the HID input stack, keyboard and trackpad verified on device |
| Firmware | Apple iBoot + ADT; third-party OS loaded via APFS boot stub + m1n1/U-Boot EFI chain |

## Documentation

- [docs/partition-layout.md](docs/partition-layout.md): partition layout, 8 GiB rootfs partition creation and ext3 parameters.
- [docs/bootloader-install.md](docs/bootloader-install.md): direct m1n1 installation (no Linux) flow (including default startup-disk icon and m1n1 white Ewok logo branding).
- [docs/macos-install.md](docs/macos-install.md): building on macOS, rootfs image creation, ESP deployment and boot verification.
- [docs/firmware.md](docs/firmware.md): preparing Wi-Fi `guam`, Bluetooth `guam-a/guam-u`, device-tree BTBF calibration, AVD firmware and trackpad `tpmtfw-j604.bin`.
- [docs/driver-progress.md](docs/driver-progress.md): driver/subsystem progress and MacBook Pro-specific gaps.

## Directory Layout

`apple/m4` is the SoC-family shared tree; this directory (`skus/macbookpro`) is the MacBook Pro SKU's build entry and board-level differences:

```text
../../ (apple/m4 family shared tree)
  include/     shared platform headers apple_m4_platform.h / m4_pgl.h
  efi/         UEFI loader and bootstrap build (parameterized by SKU=macbookpro)
                 main.c      -> BOOTAA64.EFI
                 Makefile    -> KERNEL.BIN + 16 MiB INITRAMFS.IMG
  kernel/      EwokOS kernel (10-core SMP, 16K pages by default)
  system/      shared driver/library source pool (no Makefile; build entries live in the SKU dirs)
../sku.mk      SKU resolution fragment: SKU= (or HW=) selects the SKU and includes its make.inc
This directory (skus/macbookpro)
  Makefile     system build entry: basic / desktop / kernel / efi
  drivers/     board-divergent drivers (displayd ATC/DCP tuning, SMC powerd, mtphid,
               kbdlightd, ...), installed to /drivers/macbookpro.m4/
  libs/        kuda / m4pglc / agx / bsp board backends
  bin/         board-level overrides of shared sources
  etc/         boot profiles, kernel.conf, desktop configuration
  docs/        install, partition, firmware and driver-progress docs
  tools/m1n1-install/  direct m1n1 install, recovery, icon/logo tools
  tools/firmware/      J604 trackpad Multitouch.im4p -> tpmtfw-j604.bin converter
```

## Building (macOS)

Prerequisites:

```bash
git submodule update --init hardwares projects
xcode-select --install
brew install --cask gcc-aarch64-embedded
brew install e2fsprogs e2tools
export PATH="/opt/homebrew/opt/e2fsprogs/sbin:$PATH"
```

Before the first build, prepare `hardwares/apple/m4/firmware/macbookpro/` per [docs/firmware.md](docs/firmware.md) (git-ignored). Never copy another machine's BTBF calibration file onto this one; the calibration must be extracted from this machine's device-tree property `bluetooth-taurus-calibration-bf`.

```bash
make -C hardwares/apple/m4/skus/macbookpro kernel -j"$(sysctl -n hw.ncpu)"
make -C hardwares/apple/m4/skus/macbookpro desktop_sys -j1
make -C projects/opengl HW=macbookpro.m4 ARCH=aarch64 -j1
make -C projects/imgui HW=macbookpro.m4 ARCH=aarch64 -j1
make -C hardwares/apple/m4/skus/macbookpro desktop -j1
make -C hardwares/apple/m4/skus/macbookpro efi
```

Notes:

- The system targets need `-j1` to avoid concurrent archiving of the shared `projects/llm` libraries corrupting `libllmtok.a`.
- The system `desktop` target builds Python/PyTorch/vLLM/SGLang plus the desktop; `projects/Python/3.12/Makefile` already tolerates bare-metal toolchains lacking `libgcc_eh.a`.
- Shared projects adapt to `HW=macbookpro.m4` through the board capability switches `BOARD_KUDA_LIB_DIR`, `BOARD_KLLM_SHARED_OPS`, `BOARD_KLLM_GPU_LIBS`, `BOARD_LLM_GPU_LIBS` — no board-name branches are added to shared projects.

## Updating and Deployment

See [docs/bootloader-install.md](docs/bootloader-install.md) for the direct-m1n1 second-stage boot steps, and [docs/macos-install.md](docs/macos-install.md) for rootfs and ESP deployment. Board tools live in [tools/m1n1-install/](tools/m1n1-install/README.md).

Deployment assets include the new transparent-background startup-disk icon `tools/m1n1-install/ewokos_startup_disk.icns` by default; `prepare_j604_assets.py` replaces the m1n1 stage2 boot logo with `docs/images/ewokos_boot_logo_inverted.png` by default.

## Verified Items

- Offline builds of the kernel, EFI loader, system libraries/drivers and desktop/inference stack pass;
- Target partitioning, APFS stub, ESP writing, local `bless`, and 1TR `finish_1tr.sh` (`bputil -nc` + `kmutil configure-boot`) pass;
- 8 GiB ext3 rootfs writing and hash read-back verification pass;
- The target boots EwokOS via m1n1/U-Boot EFI; built-in panel DCP 120Hz, built-in keyboard and trackpad work.

WiFi credentials and per-device calibration data never enter the repository.