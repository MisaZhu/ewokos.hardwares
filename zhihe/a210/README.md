# Zhihe A210 SODIMM V2 boot probe

This experimental target checks firmware handoff and early serial output for
an EwokOS port. The probe runs in supervisor mode using the board's existing
OpenSBI and U-Boot, checks the supplied device tree, writes to the
firmware-initialized UART4, and stops. Physical board validation is pending.

## Build

From the hardware repository root, use a bare-metal RV64 GCC and binutils
toolchain to build a flat RISC-V Image:

```sh
make -C zhihe/a210/boot
```

Set `CROSS_COMPILE` if the tools use a prefix other than
`riscv64-unknown-elf-`. The output is `zhihe/a210/boot/a210-probe.img`.

## Boot once from RAM

Connect to the board's dedicated debug UART at 115200 8N1 and interrupt normal
boot to enter U-Boot. Put the probe and the matching board DTB on the TFTP
server. The A210 U-Boot configuration sets `kernel_addr` and `dtb_addr` to
`0x80200000` and `0x8c000000`. Check those addresses on your firmware before
loading either file:

```text
printenv kernel_addr dtb_addr
tftpboot ${kernel_addr} a210-probe.img
tftpboot ${dtb_addr} a210-dev.dtb
fdt addr ${dtb_addr}
fdt print / compatible
booti ${kernel_addr} - ${dtb_addr}
```

Use the DTB for the installed board if it has a different filename. The root
`compatible` list should include `zhihe,a210`. On a successful handoff the
board should print this line directly through UART4:

```text
EwokOS A210 probe: firmware handoff and UART4 OK
```

The commands load into RAM for one boot. Reset the board to resume normal
boot.

## Check the firmware entry in QEMU

```sh
qemu-system-riscv64 -M virt -m 128M -smp 1 -nographic \
  -bios default -kernel zhihe/a210/boot/a210-probe.img
```

The probe should report that it entered from firmware and skipped UART4 on
the QEMU device tree. Press Ctrl-A followed by X to exit QEMU. This check
exercises firmware entry and the device-tree guard.

## References

- [Zhihe A210 SODIMM V2 board and debug UART](https://developer.zhcomputing.com/zh/docs/A210/Hardware-Platform/BaseBoard-Developer-Guide/A210_SODIMM_V2_baseboard_developer_guide/)
- [Zhihe BSP boot flow](https://developer.zhcomputing.com/zh/docs/2.8.1/SDK/%E5%BC%80%E5%8F%91%E7%8E%AF%E5%A2%83%E6%9E%84%E5%BB%BA/BSP_developer_guide/)
- [A210 U-Boot board device tree](https://github.com/riseproject-dev/u-boot/blob/bec6f8583ff234ca4bde20159cfeec659b1bcab8/arch/riscv/dts/a210.dts)
- [A210 U-Boot load addresses](https://github.com/riseproject-dev/u-boot/blob/bec6f8583ff234ca4bde20159cfeec659b1bcab8/include/configs/a210.h)
- [OSU OSL A210 SODIMM V2 netboot notes](https://git.osuosl.org/osuosl/a210-linux/-/tree/main?ref_type=heads)
- [A210 UART4 register layout](https://github.com/RevySR/linux/blob/a210/scmi-v4/arch/riscv/boot/dts/zhihe/a210.dtsi)
- [RISC-V Image header](https://docs.kernel.org/arch/riscv/boot-image-header.html)
