# A210 SODIMM V2 serial bring-up

This board target starts the shared EwokOS RV64 kernel using the stock A210
U-Boot and OpenSBI. It boots on one hart, uses the firmware-configured UART4,
and embeds a read-only ext2 filesystem containing the stock EwokOS serial
login and shell. Its initial allocator uses up to 128 MiB of low DDR and
stops before the device tree or any firmware reservation in that range.

## Build

Use the shared EwokOS RV64 kernel changes from
[EwokOS #244](https://github.com/MisaZhu/ewokos/pull/244), the A210 hardware
files checked out under `hardwares/`, an RV64 bare-metal toolchain, and
`mke2fs`. From the EwokOS checkout:

```sh
make -C hardwares/zhihe/a210/system rootfs
make -C hardwares/zhihe/a210/kernel \
    ROOTFS="$PWD/system/build_riscv/a210/rootfs.ext2"
```

The output is `hardwares/zhihe/a210/kernel/a210-ewokos.img`. The boot
image contains the filesystem, so it does not require a separate initrd.

## Test from the serial console

Connect the SODIMM V2 debug UART at 115200 8N1 and interrupt normal boot.
Use the board's existing TFTP setup and its matching DTB. The stock load
addresses are `kernel_addr=0x80200000` and `dtb_addr=0x8c000000`.

```text
printenv kernel_addr dtb_addr
tftpboot ${kernel_addr} a210-ewokos.img
tftpboot ${dtb_addr} a210-dev.dtb
fdt addr ${dtb_addr}
fdt print / compatible
booti ${kernel_addr} - ${dtb_addr}
```

Use the DTB from the installed firmware if it has a different filename.
The root compatible list should contain `zhihe,a210`. The commands load
the image into RAM for a single boot. Reset the board to return to its
normal boot path.

At the EwokOS login prompt, enter `guest`. The stock guest account has
no password. Run `echo A210_EWOKOS_SHELL_OK` and `uname -a`. A successful
test prints the marker and identifies the machine as `zhihe-a210`.

See the [VIPLite NPU bring-up notes](../docs/npu-bring-up.md) for the
DTB resource log and Linux reference run.
