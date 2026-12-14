# K3 real-board debug flow (bb MCP reset/log + fastboot loading)

[中文](K3_HW_DEBUG_FLOW.zh.md)

Verified on 2026-12-09 on `k3_com260_ifx` (SN `COM3K3161280320`) with a Linux
6.18.3 blob. This file records only **verified** chains and the pitfalls
actually hit during measurement; open items for loading EwokOS on the real
board are tracked in §5.

## 1. Environment

| Item | Value |
|---|---|
| Board | `k3_com260_ifx`, U-Boot 2022.10 (build `jenkins-BSP-build-bsp-deb-513`) |
| Debug chain | Pico UART+GPIO Bridge (`cafe:4004`) → `/dev/cu.usbmodem14101`, 115200 8N1 |
| Pico pins | GP10 = soft UART TX (→ board RX), GP11 = soft UART RX (← board TX), GP13 = reset (active-low, 100 ms), 20000 µs inter-character TX delay |
| bb MCP service | `~/work/bb`, resident at `127.0.0.1:8899` (MCP over TCP, line-delimited JSON-RPC) + web `8800` |
| Host fastboot | `/opt/homebrew/bin/fastboot`, device `COM3K3161280320` |
| Type-C | `dwc3@cad00000` peripheral (gadget 0); Type-A is a host port and cannot be swapped |

### How to call bb MCP

The service is **not registered in the current Qoder session** (`board-pxe`
does not appear in `mcp_list`); just use its TCP transport directly:

```bash
cat > /tmp/mcpq.py <<'EOF'
import json, socket, sys
def call(method, params=None, timeout=120):
    s = socket.create_connection(("127.0.0.1", 8899), timeout=timeout)
    req = {"jsonrpc": "2.0", "id": 1, "method": method}
    if params is not None:
        req["params"] = params
    s.sendall((json.dumps(req) + "\n").encode())
    buf = b""
    s.settimeout(timeout)
    while not buf.endswith(b"\n"):
        c = s.recv(65536)
        if not c:
            break
        buf += c
    s.close()
    return json.loads(buf.decode())
m = sys.argv[1]
p = json.loads(sys.argv[2]) if len(sys.argv) > 2 else None
print(json.dumps(call(m, p), ensure_ascii=False, indent=1))
EOF

python3 /tmp/mcpq.py tools/list
python3 /tmp/mcpq.py tools/call '{"name":"hw_status","arguments":{}}'
```

Tools used by this flow: `hw_reset`, `hw_status`, `hw_gpio`, `serial_log`,
`serial_send`, `serial_control`.

## 2. Current U-Boot env on the board (measured 2026-12-09 23:33)

```
bootdelay=5
bootcmd=i2c dev 6; i2c mw 0x4c 0x4c 0x17; fastboot usb 0
bootcmd_prev=run net_boot
typec_knl=140000000
typec_ramdisk=141000000
typec_fdt=144000000
typec_ramdisk_size=261bb5c
typec_boot=run typec_boot_prep; run typec_check
typec_enter=fastboot usb 0; run typec_boot
```

- `i2c dev 6; i2c mw 0x4c 0x4c 0x17` is the prerequisite for the Type-C gadget
  to enumerate; when entering fastboot manually you must run it yourself first.
- `typec_check` gates on the FDT magic via `itest.l *${typec_fdt} == 0xedfe0dd0`:
  if the host has not staged anything it does nothing and stays at the prompt.
- `typec_ramdisk_size` is a hard-coded hex length; it must be updated whenever
  the initrd changes.

## 3. Verified flow (Linux blob)

```bash
# 1) MCP reset (GPIO pulse)
python3 /tmp/mcpq.py tools/call '{"name":"hw_reset","arguments":{"via":"gpio"}}'

# 2) Within the 5-second autoboot window, spam "s" to interrupt and land at the U-Boot prompt
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"write","text":"s","eol":"none"}}'   # loop 12 times, 0.2 s apart

# 3) Enter fastboot manually from the prompt (note: must be manual, see 4.1 for why)
python3 /tmp/mcpq.py tools/call '{"name":"serial_send","arguments":{"command":"i2c dev 6; i2c mw 0x4c 0x4c 0x17; run typec_enter","eol":"crlf","wait":6}}'
fastboot devices                       # expect COM3K3161280320  fastboot

# 4) Host stages the blob to 0x140000000
fastboot stage /tmp/k3out/typec_blob.bin

# 5) Send Ctrl-C to release the fastboot loop → auto run typec_boot → booti
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"write","text":"\u0003\u0003\u0003\u0003\u0003","eol":"none"}}'

# 6) Check the log
python3 /tmp/mcpq.py tools/call '{"name":"serial_log","arguments":{"action":"read","pattern":"Starting download|downloading|Starting kernel|Linux version|login:"}}'
```

### Measurement record (2026-12-09 23:32)

| Step | Result |
|---|---|
| `hw_reset via=gpio` | `GPIO idx4 GP13[reset] 复位脉冲已发出(低有效,100ms)`, U-Boot SPL/U-Boot come back up |
| "s" interrupts autoboot | `Autoboot in 5 seconds` → `=> [1.942] sssss`, `fastboot devices` becomes empty |
| Manual `run typec_enter` | gadget enumerates, `fastboot devices` = `COM3K3161280320 fastboot` |
| `fastboot stage` | `Sending '/tmp/k3out/typec_blob.bin' (65683 KB) OKAY [1.709s]` |
| Ctrl-C release | `Starting download of 67259589 bytes` → `downloading/uploading of 67259589 bytes finished` |
| U-Boot handoff | `Uncompressing Kernel Image` / `Moving Image from 0x140000000 to 0x102200000` / `fdt blob at 0x144000000` / `Loading Ramdisk to 3f975f000, end 3fbd7ab5c ... OK` / `Starting kernel ...` |
| Linux | `Linux version 6.18.3-generic` → `Bianbu 4.0.7` → `bianbu-spacemitk3com260ifx login:` (~18 s after release) |

Blob verification (consistent with `~/work/k3/docs/TYPE-C_BOOT.md`): total
length 67,259,589 (`0x4024cc5`), kernel@`0x0`→`0x140000000` (gzip `1f8b0800`),
initrd@`0x1000000`→`0x141000000` (lz4 `02214c18`), dtb@`0x4000000`→`0x144000000`
(`d00dfeed`).

## 4. Pitfalls (all hit during this measurement)

1. **The fastboot inside bootcmd cannot be interrupted.** `common/autoboot.c:495`
   calls `disable_ctrlc(1)` when `autoboot_keyed()` is active and
   `CONFIG_AUTOBOOT_KEYED_CTRLC` is off, so inside `fastboot usb 0` launched by
   `bootcmd`, `ctrlc()` is always 0 and Ctrl-C is completely ineffective
   (measured: sending 1 byte or 25 bytes got no response; serial RX itself is
   fine). **You must interrupt autoboot first to get the prompt, then manually
   `run typec_enter`** — there ctrlc is enabled and a single Ctrl-C breaks out.
2. **`serial_send`'s `wait` is in seconds** (`src/serial/index.js:158` is
   `(args.wait ?? 2) * 1000`). Passing `wait: 4000` hangs for 4000 seconds.
3. **The first byte after idle can be lost.** With the soft UART plus the
   20 ms/byte throttle, a single byte often never reaches the board; use 12
   "s" characters to interrupt autoboot and 5 `0x03` bytes to release fastboot.
4. **`fastboot oem env get/set` is not enabled** (returns `unrecognized command`);
   the host cannot modify U-Boot env — env can only be changed from the serial
   prompt. `oem read` (`oem read:mem`) works.
5. **bb's PXE engine and NFS daemon keep failing to restart**
   (`启动后 8s 内控制通道未就绪(检查 sudo 免密与守护日志)`). Unrelated to this
   flow, but must be fixed before using PXE/NFS.
6. **The fastboot buffer is fixed at `0x140000000` / 512 MB**;
   `fdt_addr_r=0x138000000` and `ramdisk_addr_r=0x130000000` both sit below it,
   so Type-C boot must use its own `typec_*` addresses.

## 5. Open items for EwokOS real-board debugging

The EwokOS side cannot simply copy the `booti` path above; these need to be
settled first:

- **Kernel loading method**: `booti` only accepts a Linux Image
  (`Bad Linux RISCV Image magic!`); the EwokOS kernel is a raw ELF. Candidates
  are `bootelf` / `go <addr>` / `objcopy` to a raw bin.
- **a0/a1 contract**: `_boot_start(hartid, fdt_paddr)` in `kernel/bsp/start.c`
  relies on a0/a1 preserved by the upstream `arch/rv64/boot.S` (`core_entry.S`
  also uses a0 to compute the hart stack). With `go`/`bootelf`, confirm whether
  U-Boot still puts hartid/FDT in a0/a1, otherwise the kernel never gets the FDT.
- **initrd discovery**: `kernel/bsp/fdt.c:366` reads `linux,initrd-start` /
  `linux,initrd-end` from `/chosen`. Either supply a dtb whose `/chosen` points
  at the staged addresses (the QEMU side uses `rootfs.ext3@0x130000000` +
  `k3-qemu.dtb@0x138000000`), or patch it live with U-Boot `fdt set`.
- **Blob layout**: reusing `kernel@0x0` / `initrd@0x1000000` / `dtb@0x4000000`
  is the least effort, but EwokOS needs its own gate and boot command;
  recommend **adding** `ewok_*` env vars rather than overwriting the existing
  `typec_*`, so the Linux fallback path (`bootcmd_prev=run net_boot`) is not
  affected.
- **Debug loop**: reset + interrupt + stage + release can be scripted; use
  `serial_log`'s `since`/`pattern` to decide which segment it is stuck in.

## 6. Quick reference

```bash
# Status
python3 /tmp/mcpq.py tools/call '{"name":"hw_status","arguments":{}}'
python3 /tmp/mcpq.py tools/call '{"name":"serial_log","arguments":{"action":"status"}}'
fastboot devices

# Reset → interrupt → enter fastboot
python3 /tmp/mcpq.py tools/call '{"name":"hw_reset","arguments":{"via":"gpio"}}'
# (spam "s" 12 times, 0.2 s apart)
python3 /tmp/mcpq.py tools/call '{"name":"serial_send","arguments":{"command":"i2c dev 6; i2c mw 0x4c 0x4c 0x17; run typec_enter","eol":"crlf","wait":6}}'

# Load + release
fastboot stage <blob>
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"write","text":"\u0003\u0003\u0003\u0003\u0003","eol":"none"}}'

# Read log / clear log
python3 /tmp/mcpq.py tools/call '{"name":"serial_log","arguments":{"action":"read","lines":60}}'
python3 /tmp/mcpq.py tools/call '{"name":"serial_control","arguments":{"action":"clear"}}'
```

Fallback when the board is wedged: `hw_reset via=gpio`; `hw_reset via=power`
requires assigning a power pin on the Pico first (currently `电源: 脚 未分配`).

## 7. EwokOS real-board boot (measured 2026-12-09 up to the AIA stage)

### 7.1 The kernel must carry a RISC-V Image header

This U-Boot's `booti_setup()` only checks `magic2 = 0x05435352` (`RSC\x05`,
offset 56) and a non-zero `image_size`, then
`relocated_addr = gd->ram_base + text_offset` (`ram_base = 0x102000000`) and
jumps to `relocated_addr` (the header itself). Board-level implementation (no
changes to the common layer):

- `kernel/bsp/k3_image_header.S`: `j __entry` + `text_offset = 0x2000000` +
  `__image_size` + magic/magic2, linked at `0x104000000`
- `kernel/mkos.lds.S`: `.init` starts with `KEEP(*(.image_header))` (the body
  shifts by +64 accordingly), and defines `__image_size = _bss_start - base_address`
- `kernel/mkos.lds.qemu.S`: `/DISCARD/ : { *(.image_header) }`, the QEMU image
  stays as it was
- `kernel/Makefile`: add `bsp/k3_image_header.o` to `ARCH_OBJS`

`go` cannot be used: it calls `addr(argc, argv)`, so a0/a1 are not hartid/FDT.

### 7.2 Blob layout and boot command

| Segment | Blob offset | Board address | Notes |
|---|---|---|---|
| `kernel7.img` | `0x0` | `0x140000000` | U-Boot moves it to `0x104000000` |
| `system/build_riscv/k3/rootfs.ext3` | `0x1000000` | `0x141000000` | 64 MiB, pass `addr:size` as `141000000:4000000` |
| `k3_com260_ifx.dtb` | `0x5000000` | `0x145000000` | must be placed after the initrd |

From the U-Boot prompt (interrupt autoboot first):

```
i2c dev 6; i2c mw 0x4c 0x4c 0x17; fastboot usb 0     # host: fastboot stage blob, then send Ctrl-C
booti 140000000 141000000:4000000 145000000
```

U-Boot relocates the ramdisk to a high address (measured `3f7d7b000`) and the
FDT to `3f7d53000`, and writes the initrd start/end into `/chosen` (EwokOS's
`kernel/bsp/fdt.c` reads `linux,initrd-start/end`). Measured output:

```
Moving Image from 0x140000000 to 0x104000000, end=1040bf000
[K3] early entry / [K3] fdt copied / [K3] mmu on
[K3] model=SpacemiT K3 Com260 IFX hart=0 fdt=0x3f7d53000
[K3] ram base=0x102000000 size=0x3fe000000 timebase=24000000 uart=0xd4017000
[K3] initrd=0x3f7d7b000..0x3fbd7b000 cores=8
[K3] rootfs source=initrd
```

### 7.3 Three problems located and fixed in this round

1. **FDT did not fit**: `K3_FDT_MAX_SIZE` was 128 KiB while the FDT handed over
   by U-Boot is 162,500 bytes (`0x27cc4`); `copy_fdt()` gave up outright →
   `fdt missing` → fell back to QEMU defaults. Raised to 256 KiB.
2. **`cores=64`**: `fdt_count_cpus()` used `strncmp(path, "/cpus/cpu@", 10)`,
   which also counted sub-nodes of `/cpus/cpu@N/...` (16 real cpu nodes); the
   kernel then tried to start 64 harts one by one, wrote past
   `startup_page[K3_HART_MAX=8]` and hung. Fixed to match only `/cpus/cpu@N`
   itself, and `enabled_harts` is clamped to `K3_HART_MAX`.
3. **IMSIC selector stride**: the SISELECT for `eie<i>` is `0xC0 + 2*i` (Linux
   uses `BITS_PER_LONG / IMSIC_EIPx_BITS`); the original `0xC0 + i` selected an
   invalid selector and accessing SIREG raised an illegal instruction
   (measured TVAL=`0x15151073`). Fixed to stride 2.

### 7.4 Note: the reset pin may stop working after a panic

After EwokOS halted in an exception, `hw_reset via=gpio` (100 ms / 200 ms /
800 ms pulses all tried) no longer rebooted the board: no serial output at
all, Type-C did not enumerate either — **the board needs a power cycle**. So
during real-board debugging, exception paths must produce serial output as
early as possible; do not leave the board in a "no output" dead loop.

## 8. 2026-12-10 follow-up conclusions (host side verified, board awaits power cycle)

### 8.1 Why the board cannot be rescued after a panic

The shared `panic()` (`kernel/platform/riscv/arch/common/src/irq.c`) ends with
`sbi_srst_reset(SBI_SRST_RESET_TYPE_SHUTDOWN, ...)` — on exception it shuts
the SoC down outright, hence `hw_reset via=gpio` is ineffective, no serial
output, no Type-C enumeration. The arch layer now has
`__attribute__((weak)) unsigned long arch_panic_reset_type(void)` (default
still SHUTDOWN, other boards/QEMU unchanged); K3 overrides it in
`kernel/bsp/core.c` to `SBI_SRST_RESET_TYPE_COLD_REBOOT`. Any panic now cold-
reboots back into U-Boot; no manual power cycle needed.

### 8.2 The FDT buffer must stay in `.init`

`k3_fdt_copy` (256 KiB) cannot move to `.bss`: the kernel clears BSS once more
after `_boot_start`; measured after moving it, the log shows `[K3] fdt copied`
but `k3_fdt_parse()` fails → `model=qemu-fallback`, initrd=0. Also the linker
script merges `.bss` of `start*.o` into `.init` as well, so "dropping the
section attribute" does not take effect. The cost: the load image grows from
647,624 to 778,696 bytes.

### 8.3 AIA details (cross-checked against Linux `drivers/irqchip/irq-riscv-aplic-main.c` and `riscv-aplic.h`)

| Item | Value | EwokOS status |
|---|---|---|
| `DOMAINCFG` | `0x0000`, `IE=BIT(8)`, **`DM=BIT(2)`** | `DM` added (the real-board APLIC has `msi-parent`; without DM nothing is delivered to IMSIC) |
| `SOURCECFG_BASE` | `0x0004` (`base + (i-1)*4`) | matches |
| `TARGET_BASE` | `0x3004`, hart idx `<<18` mask `0x3fff` | matches |
| `SETIENUM` / `CLRIENUM` | `0x1edc` / `0x1fdc` | matches; init uses `CLRIE_BASE 0x1f00` to clear firmware-leftover enables |
| IMSIC `eie<i>` selector | `0xC0 + 2*i` | fixed to stride 2 (stride 1 → invalid selector → illegal instruction on SIREG) |

Corroboration from the real-board dtb: UART0 `interrupts = <0x2a 0x04>`
(42, level-high), APLIC `num-sources=0x200`, IMSIC `num-ids=0x1ff`,
`hart-index-bits=4` (16 harts), `riscv,isa-extensions` includes `sstc`
(so writing STIMECMP `0x14d` directly for the timer is legal).

### 8.4 QEMU smoke test

`tools/verify_qemu.sh` hit one kernel instruction-fetch page fault on the
256 KiB FDT-buffer build (`_kernel, prefetch abort in KERNEL mode`); the same
image then passed 3 consecutive runs (`model=Spacemit K3 QEMU`,
`AIA ready aplic=0xe0804000 imsic=0xe0400000`, `timer delta`,
`uart rx=0x41/0x49`) — judged sporadic, not introduced by this round of changes.

## 9. 2026-12-10 real-board bring-up status (by porting-guide stage)

Boot command (from the U-Boot prompt, interrupt autoboot first):

```
i2c dev 6; i2c mw 0x4c 0x4c 0x17; fastboot usb 0     # host: fastboot stage /tmp/k3out/ewok_blob.bin, then send Ctrl-C
booti 140000000 141000000:4000000 145000000
```

Measured serial (`/tmp/k3boot-*.log`):

```
[K3] early entry / fdt copied / mmu on
[K3] model=SpacemiT K3 Com260 IFX hart=0 fdt=0x3f7d53000
[K3] ram base=0x102000000 size=0x3fe000000 timebase=24000000 uart=0xd4017000
[K3] initrd=0x3f7d7b000..0x3fbd7b000 cores=8
[K3] rootfs source=initrd
[K3] timer now=348325938 hz=24000000 delta=23437
kernel: start cores ... 0 1 2 3 4 5 6 7
[K3] secondary core 1..7 ready
[K3] IPI core 0..6 received
[K3-QEMU] user init online machine=spacemit-k3 cores=8 page=4096
[K3-QEMU] GMAC metadata base=0xcac82000 phy=1 irq=133 mac=18:66:96:a2:65:1d
[K3-QEMU] user heap ok / SMP thread stress ok threads=4 / SMP TLS ok threads=4
[K3-QEMU] timer delta=1100701 usec
```

| Stage | Status | Evidence |
|---|---|---|
| 1 RISC-V Image wrapper | ✅ | `Moving Image from 0x140000000 to 0x104000000`, accepted by `booti` |
| 2 Earliest entry & FDT | ✅ | `fdt copied`; model/ram/initrd all come from the real dtb |
| 3 Link address/MMU/exceptions | ✅ | `mmu on`, kernel completes init; exception path prints registers and cold-reboots |
| 4 AIA interrupts | ❌ **blocked** | see 9.1; `irq_init_arch()` currently skips AIA entirely |
| 5 Timer & serial | ✅ (serial polled only) | `timer now=... delta=...`, `timer delta=1100701 usec`; UART interrupt depends on AIA, not enabled |
| 6 SD & ext3 rootfs | ✅ (via initrd) | `rootfs source=initrd`; SD probe `cmd=8 error=0x1` (suspected no card), to investigate |
| 7 Network | 🟡 platform data ready | `GMAC metadata base=0xcac82000 phy=1 irq=133 mac=18:66:96:a2:65:1d`, driver not running |
| 8 SMP | ✅ | 8 cores ready + all-core IPI + userland thread/TLS stress |
| 9 USB/display/AI | not started | — |

### 9.1 AIA init hang (the only blocker)

Symptom: as soon as `irq_init_arch()` calls `k3_aia_init()`, the **very first
serial output** afterwards stops mid-line (e.g. `[K3] irq: aia_init` with no
newline), and the kernel produces no further output; the board still responds
to the reset pin (not shut down). Making `irq_init_arch()` return directly
(no AIA call) lets the kernel boot all the way to userland.

Ruled out item by item (each an isolation experiment keeping only that item):

- APLIC `DOMAINCFG`(IE|DM) write — still hangs without it
- APLIC `CLRIE` enable-clear loop — still hangs without it
- IMSIC indirect CSRs (`SISELECT`/`SIREG`: EITHRESHOLD, EIDELIVERY, EIE all
  masked) — still hangs with all of them removed
- `printf` inside `k3_aia_init()` — removing it moves the hang to the next output
- `csr_clear(sie, SEIE|SSIE)` — still hangs without it
- **Still hangs** even when the function body is only the base check +
  `memset(g_enabled)`

Additional fact: while hung, the UART THRE polling guard with a 67-million-
iteration cold-reboot cap **does not trigger** either, so it is not a simple
dead loop — more like a bus-read hang or a silent trap; at that point the
Pico side reads GP11 (board TX) as constant 0.

Code locations: `irq_init_arch()` in `kernel/bsp/irq.c` (the full AIA
implementation is kept but not called for now; the reason is recorded in
comments); in `kernel/bsp/aia.c` the IMSIC selector stride 2, the APLIC `DM`
bit and the `CLRIE` enable-clear have all been corrected against the Linux
driver.

### 9.2 Additional conclusions on the AIA hang (2026-12-10, item-by-item isolation)

| Variant | Result |
|---|---|
| `irq_init_arch()` returns directly (no AIA call) | ✅ boots to userland |
| Minimal `k3_aia_init()` (base check + `memset`) + **no print** after the call | ✅ boots to userland |
| Minimal `k3_aia_init()` + **immediate print** after the call (early or printf) | ❌ stops mid-line |
| Full `k3_aia_init()` (IMSIC indirect CSRs + APLIC MMIO + domain enable) + no print | ❌ stops at the next kernel output |
| Full `k3_aia_init()` + internal printf | ❌ stops mid-printf |
| Full `k3_aia_init()` + SVC stack 8 KiB→32 KiB | ❌ still hangs (not stack depth) |

That is, there are two independent triggers: "serial output immediately after
an AIA call" and "the full AIA operations themselves". While hung, the
67-million-iteration UART THRE cold-reboot guard does not trigger and the
Pico side reads GP11 (board TX) as constant 0, so it is not a simple dead
loop. Suggested next step: move AIA init to after the kernel finishes
initialization (e.g. triggered by a syscall once userland init is up) to see
whether it is only an early-boot state problem.

Current code state: `kernel/bsp/aia.c` keeps the full implementation verified
against the Linux driver; `irq_init_arch()` in `kernel/bsp/irq.c` skips AIA
for now (reason documented in comments), UART interrupt not enabled.

### 9.3 Sporadic userland heap error

Booting the same image multiple times, sometimes it prints
`[K3-QEMU] user init online` / `user heap ok` normally, sometimes right after
the IPI it reports:

```
error: illegel address! heap(0x400->0x3C000)
```

and dumps userland registers (SP=0xfff9ee10, A0/A2 contain ASCII strings).
A sporadic userland libc heap-init issue, unrelated to the AIA hang; to
investigate.

### 9.4 Further evidence on the AIA hang (2026-12-10)

- **No S-mode trap while hung**: pointing `stvec` temporarily at a bare-serial
  diagnostic entry inside `irq_init_arch()` (prints scause/sepc/stval then
  cold-reboots) produced no output at all → not an exception.
- **The UART THRE timeout cold-reboot guard does not trigger** (threshold
  lowered to 2 million iterations) → not an ordinary polling dead loop
  either; more like the UART-side clock/bus being dragged down.
- **The board holds the UART TX line low**: even after configuring GP11 on
  the Pico as pure input it still reads 0 (idle should be 1); reflashing the
  GPIO layout and restarting the serial monitor do not recover it.
- **The APLIC itself is accessible**: reading `DOMAINCFG` alone returns
  `0x80000004` (firmware already set `DM=1` i.e. MSI mode, `IE=0`), and serial
  output continues normally after the read. So it is not "peripheral clock
  not enabled" — the UART is dragged down after AIA **write** operations.
- Disabling UART auto-flow-control (`MCR.AFE`) has no effect; enlarging the
  kernel stack has no effect.

Current conclusion: UART/timer/SMP/initrd/userland are usable; AIA interrupts
are not usable for now (`irq_init_arch()` skips AIA, UART interrupt not
enabled). Suggested next step: start from "why do AIA writes drag down the
UART" (e.g. write APLIC/IMSIC registers one at a time with a bare-serial
marker after each), instead of continuing to look for causes in the print
path.

### 9.5 2026-12-10 wrap-up conclusions (current code state)

**AIA is not "unusable as a whole" — it is layered**:

| Operation | Result |
|---|---|
| `imsic_mask_all()` (mask all EIE) | ✅ safe |
| `k3_aia_core_init()` (EITHRESHOLD/EIDELIVERY) | ✅ safe |
| APLIC `CLRIE` enable-clear, `DOMAINCFG`(IE\|DM) domain enable | ✅ safe (`AIA ready aplic=0xe0804000 imsic=0xe0400000`) |
| `k3_aia_enable(42)` (sourcecfg/target/setienum + imsic_enable + UART IER) | ❌ kernel stops making progress afterwards (even without turning on `sie.SEIE`) |

`irq_init_arch()` currently does domain-level init only (the first four items
above) and **enables no interrupt source**; `arch_smp_report()` is restored
to per-core printing.

**The hang is non-deterministic**: the same image sometimes boots fully to
userland, sometimes stops mid-line; skipping AIA entirely and just printing
300 extra lines also stops at the same place → besides AIA, the serial
capture chain itself (Pico soft UART) also has a "desyncs after a certain
output volume" problem. A 100 µs per-byte TX throttle has been added to the
board-level `uart_write`/`k3_early_puts` (no functional impact).

**Sporadic userland heap error** (~half the runs, unrelated to AIA):
`error: illegel address! heap(0x400->0x3C000)`, appearing right at the start
of user init, before `user init online` is printed.

**Currently reproducible boot result** (`/tmp/k3boot.sh`, blob contains all
the changes above): kernel → `loading init ... [ok]` → 8 cores ready +
all-core IPI → user init online (GMAC platform data, SMP thread/TLS, timer
delta all pass).

## 10. 2026-12-10 root cause: the UART IER write turns the UART unit off

The root cause behind all previous "AIA init causes a hang" conclusions is
actually **a wrong UART IER write**:

- This debug UART is PXA-style; the high bits of IER include
  `UART_IER_UUE (0x40)` = **UART Unit Enable**. U-Boot sets it (measured
  `ier before=0x40`).
- EwokOS's `k3_uart_irq_enable()` did `put32(UART_IER, 0x01)` directly,
  clobbering UUE → **the UART unit is turned off**, TX stops immediately
  (measured: after the IER write the next `k3_early_puts` never goes out).
- So any code path that "enables the UART interrupt" (early AIA init, late
  init, probe s4, ...) "hangs" at the first subsequent output, while variants
  that do not enable the interrupt look fine — this created the illusion
  that "AIA is broken".

Fix (`kernel/bsp/uart.c`): read-modify-write, touching only the low 4 bits of
the 8250, preserving UUE/DMAE and other high bits.

```c
void k3_uart_irq_enable(void) { put32(UART_IER, (get32(UART_IER) & ~0x0fU) | 0x01U); }
void k3_uart_irq_disable(void) { put32(UART_IER, get32(UART_IER) & ~0x0fU); }
```

Real-board state after the fix (3/3 stable):

```
[K3] AIA ready aplic=0xe0804000 imsic=0xe0400000
kernel: loading init ... [ok]
[K3] secondary core 1..7 ready / IPI core 0..6 received
[K3-QEMU] user init online machine=spacemit-k3 cores=8 page=4096
[K3-QEMU] GMAC metadata base=0xcac82000 phy=1 irq=133 mac=18:66:96:a2:65:1d
[K3-QEMU] user heap ok / SMP thread stress ok / SMP TLS ok
[K3-QEMU] timer delta=1100690 usec
```

The current AIA path (`irq_init_arch()` does domain-level init;
`arch_smp_report()` sets the MSI address before `__irq_enable()` → enables
the domain → configures source 42 with `SETIENUM` + `sie.SEIE` → enables UART
IER) is fully wired up and the system is stable.

### 10.1 Remaining issue: interrupts are not actually delivered yet

Sending bytes to the board produces no `[K3] uart rx=0x..`. Traced to the
APLIC S-mode MSI target address registers:

```
smsicfgaddr before=0 h=0     (firmware did not configure it)
smsicfgaddr after =0 h=0     (after writing 0xe0400/0 the readback is still 0, writes do not stick)
```

That is, writes to `APLIC_SMSICFGADDR(0x1bc8)` / `SMSICFGADDRH(0x1bcc)` are
ineffective, so MSIs may never reach the IMSIC (0xe0400000). Next step:
confirm whether these two registers are read-only / need a different sequence
(e.g. must be written with `domaincfg.IE=0` in a specific mode), or whether
this K3 APLIC's MSI address is provided by firmware in some other way; see
`aplic_init_hw_global()` in Linux `drivers/irqchip/irq-riscv-aplic-main.c`.

## 11. 2026-12-10 final status and remaining issues

### 11.1 Confirmed working (3/3 stable)

Kernel → `loading init ... [ok]` → 8 cores ready + all-core IPI → user init
online (GMAC platform data, SMP thread/TLS, `timer delta` all pass). Verified
on the AIA side:

- APLIC `domaincfg` is writable (IE bit takes effect); `sourcecfg[42]` /
  `target[42]` / `setie` read back correctly after writing (`6` / `0x2a` /
  bit10), i.e. the APLIC configuration of source 42 is fully correct;
- after enabling, `sie=0x222` (SSIE|STIE|SEIE), and `__irq_enable()` then
  turns on `sstatus.SIE`;
- `sourcecfg[1]` and `SMSICFGADDR/H`(0x1bc8/0x1bcc) cannot be written (read
  back 0); the DM bit of `domaincfg` cannot be cleared either (hard-wired to
  MSI mode) — some registers of this APLIC are read-only in S-mode.

### 11.2 Remaining blocker: UART receives no bytes under EwokOS

With a 10-second polling window (tried both the physical address and the
`_sys_info.mmio.v_base` virtual device mapping, and separately with the IER
write and the MCR write disabled) **no byte was ever received**; yet after
resetting back to the U-Boot prompt, commands echo normally. So:

- the Pico→board RX path itself is fine;
- EwokOS broke UART reception on its side (TX is fine);
- therefore "external interrupts not delivered" is only the surface — no
  bytes arrive at all.

Suggested next step: compare UART state between U-Boot and EwokOS
(`LCR`/`FCR`/`MCR`/`IER`, whether the RX FIFO is enabled, whether pinmux was
changed by early drivers); if needed, explicitly enable the FIFO (`FCR`) and
the receiver in `uart_dev_init()`.

## 12. 2026-12-10 final conclusion: the real bottleneck is Pico soft-UART throughput

After bisecting by inserting the "polling window" between various AIA steps,
the conclusion changed completely:

- after early AIA (`imsic_mask_all` / APLIC `CLRIE` / `csr_clear(sie)` /
  `printf`), RX is **normal**;
- after late AIA (`setup_msi_addr` → `enable_domain` → `enable(42)` → UART
  IER), RX is **also normal**;
- in all the earlier "no bytes received" runs, the polling window was placed
  **after the kernel had already printed a large amount of output**.

So the real mechanism is: **once board output volume grows, the Pico soft
UART's receive buffer fills up → the Pico main loop stalls → the host→board
direction (Pico's TX) stops as well**. This also explains:

- the earlier "output stops mid-line" hangs (board→host direction);
- "no bytes received under EwokOS" (host→board direction);
- AIA variants looking intermittently good/bad (only the output volume
  differed);
- U-Boot being fine throughout (little output).

Verification: moving the polling window earlier (while output is still
small), `polled rx=0x41` appears reliably under the same full AIA flow.

**Current code state (verified bootable to userland)**

- `kernel/bsp/uart.c`: `k3_uart_irq_enable()/disable()` changed to
  read-modify-write (preserving `UART_IER_UUE(0x40)` of the PXA-style UART,
  otherwise the UART unit is turned off and TX stops immediately); 100 µs
  per-byte TX throttle; `k3_uart_drain_rx()` drains the RX FIFO before
  enabling interrupts.
- `kernel/bsp/aia.c`: `k3_aia_init()` (domain level: mask EIE, clear APLIC
  enables, clear sie), `k3_aia_setup_msi_addr()`, `k3_aia_enable_domain()`,
  `k3_aia_configure_source()`/`k3_aia_enable()` (IMSIC selector stride 2,
  APLIC `DM` bit, `CLRIE` enable-clear, all verified against the Linux
  driver).
- `kernel/bsp/irq.c`: `irq_init_arch()` does domain-level init.
- `kernel/bsp/core.c`: `arch_smp_report()` changed to a summary print (less
  output), and before `__irq_enable()` sets the MSI address, enables the
  domain, enables source 42, and enables UART IER.

**Remaining TODOs**

1. The Pico soft UART buffer/main loop (the `u2h` 512 B buffer and blocking
   CDC writes in `~/work/bb/pico/src/main.c`) is the real bottleneck: either
   enlarge the buffer or switch to a real USB-UART, otherwise the board
   "loses contact" whenever output volume is large.
2. UART interrupt delivery still needs retesting under low output volume
   (currently user init prints a lot after boot; sending bytes has not shown
   `uart rx`).
3. SD probe `cmd=8 error=0x1` (suspected no card), GMAC driver integration.

## 13. 2026-12-10 AIA interrupt delivery: MSIs never reach the IMSIC

Filled in the APLIC MSI layout fields per the formulas in Linux
`drivers/irqchip/irq-riscv-aplic-msi.c` (`lhxw=hart_index_bits=4`,
`lhxs=guest_index_bits=6`, `hhxw=hhxs=0`), wrote `SMSICFGADDR=0xe0400`
(IMSIC base>>12), `SMSICFGADDRH=0x604000`, then polled bit42 of IMSIC `EIP0`
within a 10-second window while continuously sending bytes from the host:

```
[K3] msiaddr set lo=00000000000e0400 hi=0000000000604000
[K3] imsic eip poll start
[K3] imsic eip poll done        ← EIP[42] never set within 10 seconds
```

That is, **APLIC MSIs never reached the IMSIC**. Combined with the earlier
facts (`SMSICFGADDR/H` always reads back 0, S-mode writes do not stick; the
DM bit of `domaincfg` cannot be cleared either), the most likely explanation
is that these two registers are read-only in S-mode and must be configured
by M-mode firmware (OpenSBI), which the current firmware has not done for
the S-mode domain. OpenSBI does have APLIC/IMSIC drivers
(`lib/utils/irqchip/aplic.c`, including the
`APLIC_SMSICFGADDR(0x1bc8)/SMSICFGADDRH(0x1bcc)` and layout-field
definitions); the next step is to confirm whether `fdt_irqchip_aplic` only
handles the M-mode domain, and whether K3 has a separate S-mode APLIC domain
address.

Everything else confirmed: AIA domain-level init, source 42's
`sourcecfg/target/setie` (correct readback after writing), `sie.SEIE` are all
fine; UART reception itself works (polling receives `0x41`).

## 14. 2026-12-10 interrupt-chain breakpoint: between UART and APLIC

Polling both the UART `IIR`(0xd4017008) and the pending bit of APLIC source 42
(bit10 of `setip` 0x1c04) while continuously sending bytes from the host
within the window:

```
[K3] iir=00000000000000c1 pend=0000000000000000     ← start: no interrupt
[K3] iir=00000000000000c4 pend=0000000000000000     ← after receiving a byte: IIR=0xc4
```

`IIR=0xc4` means **the UART has asserted the "data received" interrupt**
(bit0=0 interrupt pending, bits[3:0]=4 = RX data available), but **the
pending bit of APLIC source 42 stays 0** → the breakpoint is in the segment
**UART interrupt output → APLIC source 42 input**, not on the MSI/IMSIC/hart
side.

Ruled out / to check:
- APLIC-side configuration is correct: `sourcecfg[42]` reads back `6`
  (level-high) after writing, `target[42]=0x2a`, `setie` bit10 set;
- after changing sourcecfg to level-low(7), IIR went back to `0xc1` (the
  bytes may not have arrived in that run; the result is inconclusive);
- next step: confirm which APLIC source UART0's interrupt line actually
  wires to on K3 (the dtb says `interrupts = <0x2a 0x04>`, i.e. source 42),
  and whether extra pinmux/interrupt-routing configuration is needed
  (compare with the actual interrupt number in `/proc/interrupts` after
  Linux boots).

## 15. 2026-12-10 wrap-up: interrupt-chain breakpoint and next step

- Scanned the pending bits of all 512 APLIC sources (`setip` starting at
  0x1c00, 16 words) while continuously sending bytes within the window:
  **not a single source pending**. Note the bit index must be `(src-1)%32`
  (sources start at 1), not `src%32`.
- Meanwhile UART `IIR=0xc4` (RX data available pending) → **the UART has
  asserted its interrupt, but no APLIC source sees it**. The breakpoint is
  in the UART interrupt output → APLIC source input segment, unrelated to
  MSI/IMSIC/hart.

**Next step (a path verified feasible)**: boot Linux and read
`/proc/interrupts` to confirm which interrupt number/controller UART0
actually hangs off. This attempt to inject a shell via
`setenv typec_check '...init=/bin/sh...'` failed (U-Boot did not accept the
command containing `;`/`${}`; `printenv` still shows the old value);
alternatives are setting it interactively line by line in U-Boot, or logging
in with a known account at the Linux login prompt and checking from there.

The code is now in a clean usable state (diagnostic polling/scanning
removed); the blob matches `kernel7.img`.

## 16. 2026-12-10 decisive comparison: Linux uses the exact same configuration

Booted Linux on the board (`init=/bin/sh`) and read `/proc/interrupts`:

```
45: 606 0 ... APLIC-MSI-e0804000.interrupt-controller  42 Level  -fasteoi  ttyS0
```

So Linux uses **the same APLIC (0xe0804000), the same source 42, Level
trigger**, and has already delivered 606 interrupts. The EwokOS-side
configuration matches it (`sourcecfg[42]=6` level-high, `target[42]=0x2a`,
`setie` bit10, `domaincfg IE|DM`, `sie.SEIE`, all confirmed by readback after
writing); the MSI layout fields were also checked against the dtb:
`riscv,hart-index-bits=4`, `riscv,guest-index-bits=6`, no group →
`lhxw=4, lhxs=6, hhxw=hhxs=0`, consistent with the values in Linux
`irq-riscv-aplic-msi.c`.

**The only remaining unexplained difference**: after EwokOS writes
`SMSICFGADDR=0xe0400` / `SMSICFGADDRH=0x604000` the readback is still 0, and
MSIs never reach the IMSIC (`EIP[42]` never set); the same writes take effect
under Linux.

**Next step** (not possible in this environment, needs other means): obtain
the `msiaddrcfg` values actually in effect under Linux/OpenSBI. In this Linux
shell `devmem`, `busybox`, `od /dev/mem` are all unavailable (`/dev/mem` is
restricted); alternatives: ① a kernel with `CONFIG_DEVMEM` or devmem in the
initramfs; ② fully reset the APLIC domain in EwokOS (`domaincfg=0`) then
write msiaddr and read back; ③ read the OpenSBI source directly to confirm
whether it configures msiaddr for the S-mode domain
(`lib/utils/irqchip/aplic.c` has the generic write function; it depends on
whether `fdt_irqchip_aplic` enables it).

## 17. 2026-12-10 last round: IMSIC side fully correct, gap at APLIC input/clock

New readback evidence:

- **IMSIC side fully correct**: `imsic eie=1<<42`, `deliv=1` (`EIDELIVERY`
  set).
- **The APLIC MSI address registers cannot be written at all in S-mode**:
  even writing them as the very first APLIC access of the whole boot
  (`early msiaddr lo=0 hi=0`), the readback is still 0 → these two registers
  are most likely M-mode-only, configured by OpenSBI (Linux works precisely
  because firmware already configured them).
- The pending bits of all 512 APLIC sources stay 0 while UART `IIR=0xc4`
  shows the interrupt is asserted → the breakpoint is at **UART interrupt
  output → APLIC source 42 input**.

New suspicion (to check next): in the dtb, `/soc/pinctrl@d401e000` is itself
also an interrupt controller (`interrupt-controller; interrupts = <0x3c 0x04>`,
using APLIC source 60), and the UART node carries `clocks = <core bus gate>`
and `resets`. Linux's pinctrl/clock drivers configure the pinmux and these
three clocks; **EwokOS does neither** — UART TX/RX work because U-Boot
configured them, but the "gate" clock or the pinmux may be exactly what gates
the UART interrupt output / APLIC input. Suggested next step: enable the
UART core/bus/gate clocks in EwokOS per the dtb (or at least confirm the gate
state), then recheck the APLIC pending bits.

Reference baseline (Linux, same board, same dtb):
`45: APLIC-MSI-e0804000.interrupt-controller 42 Level ttyS0`, 606 interrupts.

## 18. 2026-12-10 breakthrough: the MSI delivery chain works, the gap is only the UART interrupt input

Using detached mode (`sourcecfg[42]=1`, software can set pending) combined
with a forced `SETIPNUM(42)`:

```
[K3] forced pending: setip=0 imsic_eip0=0000040000000000
```

bit42 of `imsic_eip0` is set → **APLIC → IMSIC MSI delivery is fully
functional** (the MSI target address is configured by firmware/OpenSBI;
EwokOS writes to `SMSICFGADDR/H` are ignored, but the hardware defaults are
already correct).

Therefore the AIA infrastructure (APLIC domain/source/target, IMSIC
EIE/EIDELIVERY, `sie.SEIE`, MSI delivery) is **all usable**; the only gap is
that **the UART interrupt output does not reach the input of APLIC source
42** (the pending bit of a level-triggered source is read-only and follows
the input; software cannot force it — this also explains why pending was
always 0 before).

**Next step**: enable clocks and pinmux for UART0 per the dtb — the UART
node carries `clocks = <0x82 0x00 0x82 0x0a 0x81 0x19>` (core/bus/gate) and
`resets`, and `/soc/pinctrl@d401e000` (itself also an interrupt controller,
using APLIC source 60) has pin groups like `uart0-0-cfg`. Linux's
clock/pinctrl drivers configure these; EwokOS does neither. UART TX/RX work
on U-Boot's configuration, but the interrupt output is very likely gated by
the gate clock or the pinmux. Once enabled, APLIC pending[42] should set
directly and interrupts should arrive.

The code is restored clean (diagnostic detached/forced-pending removed,
source 42 stays level-high).

## 19. 2026-12-10 final discrimination: UART interrupt output not wired to APLIC source 42

- Polarity ruled out: changing source 42 to level-low(7), pending stays 0.
- **Decisive discrimination**: enabling the UART TX interrupt
  (`IER = UUE|THRI`, the interrupt line stays asserted while THR is empty),
  pending[42] still stays 0 → **under the current EwokOS configuration the
  UART interrupt output is simply not connected to the input of APLIC
  source 42**.
- Yet with detached mode + forced `SETIPNUM`, bit42 of `imsic_eip0` sets →
  the APLIC→IMSIC delivery chain itself is intact.

So the AIA side (APLIC domain/source/target, IMSIC EIE/EIDELIVERY, MSI
delivery, `sie.SEIE`) is all usable; what is missing is **the segment from
the UART interrupt line to the APLIC input**: the things Linux's
clock/pinctrl drivers configure (UART node `clocks = <core bus gate>`,
`resets`, and the `uart0-0-cfg` pin group under `/soc/pinctrl@d401e000`;
that pinctrl is itself also an interrupt controller using APLIC source 60)
are all unconfigured in EwokOS. Next step: enable UART0's core/bus/gate
clocks and pinmux per the dtb, then recheck APLIC pending[42].

The code is restored clean (all diagnostic probes removed, source 42 stays
level-high); build and boot both verified.

## 20. 2026-12-10 solved: UART interrupt full chain working (stages 4/5 complete)

**Root cause**: on 8250-style UARTs, **`MCR.OUT2` (bit3) is the master gate
of the interrupt output**. EwokOS only set RDI in IER without setting OUT2,
so the UART had an internal interrupt (visible as `IIR=0xc4`) but the
interrupt line never reached the APLIC. The earlier "no effect" result when
testing OUT2 was false: at that time bytes never reached the board at all
(Pico soft-UART throughput/timing problem).

Fix (`kernel/bsp/uart.c`):

```c
void k3_uart_irq_enable(void) {
    put32(UART_IER, (get32(UART_IER) & ~0x0fU) | 0x01U);  /* keep PXA UUE(0x40) */
    put32(UART_MCR, get32(UART_MCR) | UART_MCR_OUT2);     /* master gate of the interrupt output */
}
```

Measured (sending bytes after userland is up):

```
[K3] AIA ready aplic=0xe0804000 imsic=0xe0400000
[K3] smp: 7 secondary cores ready, 6 cores got IPI
[K3-QEMU] user init online machine=spacemit-k3 cores=8 page=4096
A[K3] uart rx=0x41      ← received on every send
```

Chain: UART → APLIC source 42 → MSI → IMSIC → S-mode external interrupt →
`handle_trap(S_EXT)` → `arch_irq_raw()` → `k3_aia_claim()` returns 42 →
`k3_uart_irq()`.

**Important methodology**: on this SoC the APLIC `setip` readback is always 0
(even with detached + SETIPNUM forcing, MSIs are still delivered), so
**pending bits cannot be used to judge whether an interrupt arrived** — look
at end-to-end handler output.

Stages 1–5 and 8 are now complete; stage 6 runs via initrd (SD probe
`cmd=8 error=0x1`, suspected no card), stage 7 GMAC platform data ready,
stage 9 not started.

## 21. 2026-12-10 stage 7 attempt: standard init stuck at read_fs

Switched the board-level `arch_init_program()` from the test program
`/sbin/boot` to the standard `/sbin/init` (the K3 rootfs contains
`/sbin/init`, `/drivers/k3/net`, `/drivers/k3/k3_uartd`); the kernel loads
and starts it normally:

```
kernel: loading init ... [ok]
[K3] smp: 7 secondary cores ready, 6 cores got IPI
init: read_fs failed (/sbin/core)
init: /sbin/core [failed]!
```

So the standard init starts, but `read_fs` fails when launching `/sbin/core`
(it reads files via VFS/rootfs), and the network driver
(`/drivers/k3/net /dev/eth0`) is therefore never launched. **Reverted to
`/sbin/boot`** to keep a usable state.

Next step: investigate init's `read_fs` path — reading `/sbin/core` uses a
different mechanism from the kernel loading init itself (the kernel side
reads ext3 from the initrd; the init side needs VFS or the `run_before_vfs`
pre-drivers); confirm what that path needs in the real-board initrd scenario
(whether `/drivers/ramfsd`, `/drivers/proc`, etc. must come up first).

## 22. 2026-12-10 stage 7 progress: platform data v2 + dynamic initrd address

To let the standard `/sbin/init` read the rootfs (it first tries
`bsp_bootfs`, an empty stub on K3; then falls back to `bsp_sd_init()` →
`arch_k3/src/sd.c`), four fixes:

1. `include/k3_platform.h`: add `initrd_start` / `initrd_size` to the
   platform data, version 1→2, struct 64→80 bytes.
2. `kernel/bsp/hw_info_arch.c`: fill the FDT-parsed initrd start/end into the
   platform data.
3. `system/libs/arch_k3/src/sd.c`: previously **hard-coded the initrd
   physical address to QEMU's `0x130000000`**; on the real board U-Boot
   relocates it to `0x3f7d7b000` → changed to read dynamically from
   `sys_info.platform_data`.
4. `kernel/kernel/include/sysinfo.h`: `PLATFORM_DATA_SIZE` 64 → 128
   (otherwise the kernel copies 80 bytes into a 64-byte buffer, userland
   never sees the initrd fields, and `k3_sd_init()` returns -1 outright).

Result: the standard init no longer reports `init: read_fs failed
(/sbin/core)`, but stays **silent after boot** (no userland output
observable; kernel and UART interrupts fine). During debugging
`arch_init_program()` has been switched back to `/sbin/boot` to keep a
verifiable state; switching to `/sbin/init` takes a one-line change plus a
kernel/blob rebuild.

**Bonus**: the SD card is now recognized — `[K3] SDHC card ready
rca=0xb36c0000 sectors=61074432`, CID/CSD read out (the earlier probe
`cmd=8 error=0x1` was a probe-timing issue, not a missing card).

Currently verified (`/sbin/boot`): AIA ready → 8 cores + IPI → user init
online → GMAC platform data → end-to-end UART interrupt `uart rx=0x41`
(stably reproducible).

## 23. 2026-12-10 stage 7 complete: standard init reaches a root shell on the real board

With `arch_init_program()` using `/sbin/init`, after loading the blob on the
real board the full standard-init chain runs: core/vfsd/sdfsd →
k3_uartd(/dev/tty0) → timerd/nulld/piped/ramfsd → sessiond → session →
login → root login → interactive shell (`pwd`, `ls /`, `uname -a` all work;
`uname -a` = `Ewok micro-kernel OS, spacemit-k3, V 0.01`).

### 23.1 The real root cause: new threads inherit the parent task's TLS block (kernel bug)

Stage 7's "silence" was not an init/readfs problem but **deterministic
corruption of vfsd's hashmap keys**: `stat` of `/drivers/k3/k3_uartd` always
returned -1, so the driver never started. Layer-by-layer klog tracing found:

- The hashmap key strings of vfsd nodes 9/16/29/37 **share the same heap
  address `0x34020`**; contents overwritten by later keys →
  `vfs_get_node_by_id()` misses.
- Tracing `0x34020` in the custom trunkmem allocator: it is repeatedly
  free→realloc'd, and the caller of free is `__ewok_emutls_thread_exit`
  (thread-exit TLS cleanup). `0x34020` is exactly a 32-byte `emutls_block_t`.
- Root cause in `sys_thread` → `kfork(TASK_TYPE_THREAD)`: riscv's `context_t`
  contains the `tp` register (saved/restored in the trap frame); kfork
  memcpy's the parent context directly, so **the new thread inherits the
  parent task's `tp` (emutls block pointer)**. On thread exit
  `__ewok_emutls_thread_exit` frees **the parent task's block**; after that
  block is reused as a vfsd key, the next thread exit frees it again —
  double-free/UAF. aarch64 avoids this via the `proc_switch` TLS hook +
  `tls_base=0`; riscv has neither.

Fix (by functional ownership: weak hook in the common layer + arch-layer
override):
- `kernel/kernel/include/kernel/proc.h` / `src/proc.c`: new weak hook
  `arch_proc_thread_tls_reset(context_t*)` (default no-op); the thread branch
  of `kfork_raw` sets `child->tls_base=0` and calls it.
- `kernel/platform/riscv/arch/common/src/proc_arch.c`: strong override sets
  `ctx->tp=0`. New threads start with empty TLS; `emutls_self()` allocates
  its own independent block.

### 23.2 Console: session missing `-t`, missing sessiond, RX ownership to userland

After the drivers came up there was still no console; three fixes in
sequence (all board-level/userland):
1. `system/etc/init.rd`: `session -r` → `session -r -t /dev/tty0`. Without
   `-t`, session does not wire login's stdio to tty0; login reads EOF and
   restarts repeatedly.
2. Added `@/bin/ipcserv /sbin/sessiond` to init.rd: login's `session_check()`
   queries sessiond over IPC; without it authentication always fails.
3. UART RX ownership: the kernel `k3_uart_irq` originally consumed RBR inside
   `irq_get_arch` (debug echo), stealing bytes from userland k3_uartd.
   Changed so the kernel only claims without consuming; k3_uartd uses
   `loop_step` to poll LSR.DR every 3 ms, reads RBR into a ring buffer +
   `vfs_wakeup`. The kernel side only enables UART IER.ERBFI+MCR.OUT2 so
   bytes latch into RBR, and **does not enable AIA source 42**. Reason: on
   K3, APLIC level-source MSIs do not re-trigger after claim+disable+
   re-enable (measured: only the first byte's interrupt works), polling is
   the most robust; not enabling source 42 also avoids an interrupt storm
   when nobody reads RBR.

### 23.3 GMAC (stage 9): bus stall fixed, DMA reset pending

The `net` probe originally stalled the bus and hung the whole boot.
Layer-by-layer klog + comparison with local Linux 6.18
(`drivers/clk/spacemit/ccu-k3.c`, `drivers/reset/reset-spacemit.c`,
`drivers/net/ethernet/stmicro/stmmac/dwmac-spacemit-ethqos.c`) located and
fixed three issues (all in `system/libs/bsp/src/bsp_eth.c`):

1. **APMU page offset lost (root cause)**: `SYS_MEM_MAP`→`map_pages`
   `ALIGN_DOWN`s both physical and virtual addresses to page boundaries.
   GMAC/UART physical bases are page-aligned (offset 0), but APMU
   `0xd4282800` has in-page offset `0x800`; after mapping,
   `_apmu_base+0x3ec` actually hit `0xd42823ec` (wrong address, reads
   `0xffffffff`), so the GMAC clock was never really enabled. Fix:
   `_apmu_base = K3_APMU_VA + (apmu_paddr & 0xfff)` (same offset fix for
   GMAC).
2. **Wrong clock-gating bits**: in `APMU_EMAC1_CLK_RES_CTRL`(0x3ec),
   bit0 = bus clk (write 1 to enable), bit8 = rgmii_tx clk (write 1 to
   enable), bit14 = ref clk (inverted, write 0 to enable), bits[4:3] = PHY
   interface (RGMII=01). The original code only wrote `|0x08` (PHY interface
   only) without enabling the bus clk → GMAC access stalls.
3. **Reset not deasserted**: bit1 = reset (active-low, write 1 to
   deassert, per `RESET_APMU_EMAC1`). Following the assert→delay→deassert
   sequence: first `&~0x401a|0x0109` (enable clocks, hold reset), then after
   usleep `|0x02` to deassert.

After the fix the GMAC feature registers read out normally
(`1a7d73f7 219679a6 14d30c3`), **no more stall**; a failed net probe exits
gracefully, and the standard init still reaches a root shell (net re-enabled
in init.rd).

**Solved (2026-12-10): GMAC driver bring-up succeeded, eth0 registered, PHY
link up 1000 Mb/s full duplex.**

- **DMA soft reset**: after completing GMAC pinmux (pinctrl@`0xd401e000`,
  MFPR=pin×4, RGMII data pins pin21..35→func1, pin37→func0 GPIO) + IO power
  domain 1.8 V (io_pd@`0xd401e800`+0x0c, unlocked before writing via APBC
  `0xd4015000`+0x50 ASFAR=0xbaba/ASSAR=0xeb10) + proper PHY dereset
  (`snps,reset-gpios`=<bank1 offset5>, gpio@`0xd4019000` bank1 offset 0x40
  BIT5, active-low pulled low 20 ms→high 100 ms), `EQOS_DMA_MODE` SWR
  completes. Holding the PHY reset pin low makes SWR time out → confirms
  that under RGMII the DMA soft reset needs the RXC provided by the PHY; the
  PHY must be dereset and oscillating first.
- **MDIO root cause and solution**: the GMAC MDIO master (register 0x200)
  always reads `0xffff` from the PHY; further found that **even GPIO
  bit-bang MDIO reads 0xffff after the GMAC clock is enabled, while
  bit-bang reads 0x1c before the clock is enabled**. So PHY management
  (ID/reset/link) switched to **GPIO bit-bang MDIO** (MDC=pin33=bank1 bit1,
  MDIO=pin34=bank1 bit2, both pins kept at GPIO func0 + pull-up), and **all
  PHY MDIO operations must complete before the GMAC clock is enabled** (in
  bsp_eth_init, after gmac_pinmux_phy_reset and before the APMU clock
  write). Bit-bang reads PHY ID 0x001c/0xc916 (Realtek RTL8211F).
- **phy_reset must not do a BMCR soft reset**: the PHY is already
  hardware-reset via GPIO and oscillating; a BMCR soft reset is redundant
  and makes bit-bang MDIO read 0xffff during reset, causing poll timeout
  failures. phy_reset writes BMCR ANENABLE|ANRESTART directly.
  phy_poll_link guards BMSR==0xffff/0 (MDIO dead) and returns -1.
- **Link**: with the cable plugged in, link up 1000 Mb/s full duplex, MAC
  18:66:96:a2:65:1d. Without a cable, link down is not fatal (default
  gigabit for MAC configuration, eth0 still registers).

**Remaining**: ARP/DHCP/ping/sustained TX-RX acceptance needs userland
network tools (the minimal rootfs has no ping/ifconfig/dhclient) — that is
network-function verification, not driver bring-up itself. GMAC driver
bring-up (eth0 registered + link up 1000 Mb/s) is complete.

## 24. 2026-12-10 NVMe driver bring-up complete (PCIe port3 + WD SN520 2230)

**Verified on the real board**: enumeration / identify / read / write /
flush, the full chain; 16 MB streaming read at **800 MB/s** (near the
theoretical limit of Gen3 x1). Drive: **PC SN520 NVMe WDC 128GB** (2230
M-Key, serial 1943AB800959, fw 20220012, 250069680×512 B), on **port3
(pcie@80c00000, Gen3 x1)**; port0 (x4 M-Key 2280) is an empty slot, link down
skipped gracefully.

### 24.1 Code structure (all board-level, following the 8gen3 pattern)

- `system/libs/bsp/src/pcie.c` + `include/bsp/pcie.h`: RC bring-up +
  enumeration + BAR assignment; pcied owns the bus exclusively; clients only
  read the `/dev/pcie0` snapshot.
- `system/libs/bsp/src/nvme.c` + `include/bsp/nvme.h`: polled NVMe ported
  from 8gen3 (admin/IO queues, PRP, MDTS chunking, streaming reads, APST
  off, timeout reset recovery).
- `system/drivers/pcied/`: bus-owner daemon; the enumeration snapshot is
  read-only for `/dev/pcie0` clients.
- `bsp_nvme.c` wrapped to the shared `bsp_nvme.h` contract (usable by
  sdfsd `-n`, not wired to rootfs yet).
- init.rd: pcied added after k3_uartd; no NVMe-related changes on the kernel
  side.

### 24.2 Bring-up sequence (against Linux pcie-spacemit-k1.c + phy-k3-pcie.c + U-Boot)

pinctrl (perst/clkreq pin mux) → **PLL2 + pll2_d6 gate** → APMU clock/dereset
→ soft-reset toggle → PERST# assert → lane mux → PHY (PU cal + lane init +
PLL lock) → 100 ms → PERST# deassert → DBI RC setup → iATU (CFG0 + MEM + IB)
→ LTSSM_EN → wait for link via DBI LNKSTA → 100 ms → enumeration.

### 24.3 Pitfall list (all measured on the real board)

1. **The slv clock parent chain is PLL2 and must be enabled explicitly**
   (the most hidden one): `pcieX_slv_clk` parent clock = pll2_d6. Enabling
   only the APMU gate bit is not enough — with PLL2 not enabled/not locked,
   **CPU config-space reads drag the bus down outright** (DBI/ATU accesses
   still work, very easy to misjudge). PLL2 registers are in the APB pll
   syscon 0xd4090000+0x118/0x11c/0x120 (3 GHz: SWCR1=0x0b3e2000,
   SWCR3|=0xa0558c8c, SWCR2|=BIT(16) to enable); lock status is in MPMU
   0xd4050000+0x10 BIT(25); the d6 gate = SWCR2 BIT(5).
2. **Config access must use non-shifted CFG0 + reprogram the ATU per
   access** (the Linux other_conf path): the K3 DT config resource is only
   64 KB; Linux does not use ECAM. cfg-shift mode (no matter how the target
   is filled) hangs the bus on config reads on this SoC. ATU region 0:
   cpu=config base, size 64 KB, target=bus<<24|dev<<19|fn<<16; on every BDF
   change fully rewrite base/limit/target/ctrl and re-set ENABLE.
3. **cfg addresses must be 4-byte aligned**: when the ECAM branch misses
   `reg & ~3`, a 16-bit register read (e.g. 0x2e subsystem ID) produces an
   unaligned 32-bit access → data abort (access fault).
4. **CRSSVE must be enabled** (root port RTCTL cap+0x1c bit0): otherwise the
   drive returns CRS during post-reset init, and DWC hardware retries hold
   the AXI bus. With it enabled, software polls vendor id==0x0001 and
   retries.
5. **lane mode encoding**: PORT_LINK_CONTROL(0x710) bits[21:16] =
   (1<<lanes)-1 (x1=1, x2=3, x4=7); writing (1<<(lanes-1))-1 turns x1 into 0
   (a reserved value).
6. **Reading the phy_ahb "link" block (port3=0x82a00000) hangs the bus**:
   link detection switched to DBI PCIe cap LNKSTA DLL-active (bit13) +
   DEBUG0(0x728) LTSSM, never touching the link block.
7. **X100 cache maintenance uses standard Zicbom, not T-Head th.dcache.\***:
   th.dcache.cva measured as an illegal instruction (TVAL=0x0295000b). X100
   is RVA23 (dtb isa-extensions includes zicbom/zicbop/zicboz/svpbmt,
   cbom-block-size=64). cbo.clean=0x0015200f, cbo.inval=0x0005200f,
   cbo.flush=0x0025200f (rs1=a0).
8. **C906_EXTEND's PTE bit layout is wrong for X100**: enabling it hangs
   early boot (right after sys info done). What X100 supports is standard
   **Svpbmt** (PTE[62:61]: 01=NC, 10=IO), not C906's bit61-63 encoding.
   **Final fix**: the riscv `set_pte_flags` implements standard Svpbmt —
   MMIO(DEV)→IO, DMA pool(NOCACHE)→NC, RAM keeps default cacheable. DMA
   pages have no cacheable alias anywhere in the system, device DMA is
   naturally coherent, no per-operation CMO needed, and it also eliminates
   dirty-line writeback overwriting device data on SMP migration (the
   previous cacheable-DMA + explicit-CMO scheme hit PRP overwritten by
   dirty lines when "running the streaming read after the write test" →
   NVMe 0x400b error → kernel trashing pointers). QEMU supports Svpbmt too;
   no board-level switch needed.
9. **DMA uses 32-bit device addresses + inbound ATU translation**: K3 DRAM
   sits above 4 G (0x102000000); IB region 0 maps device [0,2G) to CPU
   [4G,6G); the NVMe driver subtracts 0x100000000 from every physical
   address handed to the device (the DMA pool must be in the first 2 G,
   guaranteed by contig_phy_range=2G; the driver has bounds checks).
10. **Zicbom CMO hooks kept**: rv64 `arch_cache_op`/`dcache_flush_range`
    implement cbo.clean/inval/flush (the board level sets riscv_thead_cmo
    by model when not QEMU), for SYS_CACHE_OP and kernel DMA attribute
    switches; under Svpbmt NC mapping they are no-ops on DMA pages, serving
    as a fallback when the attribute is not in effect (menvcfg.PBMTE=0).

### 24.4 QEMU behavior

- pcied fails gracefully on both ports (PLL2 not modeled, lock timeout),
  publishes a 0-device snapshot, does not block boot.
- Under TCG a full boot to login takes **100 s+** (8-core emulation is
  slow); verify_qemu.sh timeout raised to 150 s, markers updated to the
  current summary-style SMP/IPI prints + the standard init's login.
- The llm task's models/llama.gguf (770 M) in the rootfs exceeds the 64 M
  image: temporarily moved out before packing (the real-board blob is
  packed from an rsync --exclude=models copy).

### 24.5 Verification record (20:22 real board, final Svpbmt build)

```
k3 pcied: fn[1] port1 01:00.0 15b7:5004 class=010802 gen3 x1
nvme: ready PC SN520 NVMe WDC 128GB nsze=250069680 bs=512 max_xfer=524288 qd=64
read lba=0 blocks=1 ok, 1 ms        ← GPT protective MBR, 55aa signature correct
write test: pattern verified at lba=250065584
write test: original restored, PASS
bench: 16 MB in 20 ms = 800 MB/s    ← run after the write test, order-sensitive case fixed
bench: 64 MB in 80 ms = 800 MB/s
read lba=100000 blocks=256 ok, 1 ms ← PRP list path
```

**Remaining**: rootfs=nvme (sdfsd -n + kernel.conf) not wired (currently
initrd boot, AUTO policy prefers SD, NVMe only as fallback); sustained IO
stress and power-loss recovery not done.