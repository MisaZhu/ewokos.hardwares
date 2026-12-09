# A210 VIPLite NPU bring-up

The A210 BSP reports the VIPLite NPU resources described by the firmware
device tree. This gives the driver work a board-specific MMIO range and
interrupt specifier while leaving the device untouched. The log reports
the DTB description. NPU initialization and inference are future
milestones.

## Check the resources on the board

Build the [A210 kernel image](../kernel/README.md) with this hardware
revision and its matching EwokOS checkout. Boot the image from RAM with
the DTB from the installed firmware. Keep the UART4 console log from
U-Boot through the EwokOS shell.

For the A210 EVB DTB shipped with Zhihe's Buildroot SDK v2.8.1, the
`/soc` child with compatible string `verisilicon,vipcore0` describes the
following resources.

```text
a210: VIPLite DT resources base=0x7000000 size=0x10000 irq=71
```

The address and size come from `reg`. The printed interrupt is the
single cell from `interrupts`. A driver must still resolve its controller
and register an interrupt handler. An absent, disabled, ambiguous or
unsupported NPU description leaves the normal A210 boot path available.
This probe accepts the identity-mapped `/soc` layout used by the vendor DTB.

From the build machine, the matching DTB can be inspected with
`fdtget`. Substitute the NPU node from your firmware if its node name
differs from the example.

```sh
fdtget -t s a210-evb.dtb /soc/vipcore@0x07000000 compatible
fdtget -t x a210-evb.dtb /soc/vipcore@0x07000000 reg
fdtget -t u a210-evb.dtb /soc/vipcore@0x07000000 interrupts
```

## Capture a Linux reference

Use a matching Zhihe Linux SDK image to establish that the same board can
execute an NPU graph. The vendor guide covers driver and runtime versions,
model conversion, and deployment. [Zhihe AI quick start](https://developer.zhcomputing.com/en/docs/SDK/Quick-start-guide/AI_quick_start_guide/)

```sh
uname -a
dmesg | grep -i VIPLite
```

Run the vendor MobileNet example with the A210-compiled graph and sample
image. Save the classification output alongside the driver and runtime
versions. Record the model digest and input so a later EwokOS run can use
the same reference.

```sh
./torq_mobilenet_demo model/mobilenet_v2.torq model/bell.jpg
```

The Linux SDK provides the VIPLite kernel module and TORQ Runtime. The full
corresponding VIPLite driver source and a native EwokOS runtime are not
established by the publicly inspected SDK distribution. The existing
`vipcore.ko` has a Linux kernel ABI and the vendor shared runtime targets
Linux user space. [Zhihe BSP guide](https://developer.zhcomputing.com/zh/docs/2.8.1/SDK/%E5%BC%80%E5%8F%91%E7%8E%AF%E5%A2%83%E6%9E%84%E5%BB%BA/BSP_developer_guide/)

## Connect the driver and TOQR

1. Use the matching driver source or documented hardware and runtime
   interfaces to implement power, clocks and reset, interrupt handling,
   DMA and address translation, and cache synchronization.
2. Bring up submission and completion with a small compiled A210 graph.
   Check the output against the Linux reference and exercise errors,
   timeouts, and resource cleanup before adding a model backend.
3. Add a named NPU graph module to TOQR. Bind its input/output tensors and
   execution mode explicitly. Keep the NPU graph format separate from the
   GGUF consumed by the existing RVV module. For LLMs, first establish
   prefill and decode boundaries, KV-cache ownership, and error handling.
   MNN's A210 delegate shows a graph-level integration on the vendor stack.
   [MNN #5197](https://github.com/alibaba/MNN/pull/5197)
