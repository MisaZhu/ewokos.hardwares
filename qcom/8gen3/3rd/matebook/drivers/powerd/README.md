# Huawei MateBook E Go (gaokun3) battery + power driver

`powerd` is the gaokun3 member of the 8gen3 power-daemon family.  It owns
`/dev/power0` with the shared 3-byte battery protocol and serves it from the
Huawei embedded controller (EC), and it keeps the `reboot` / `shutdown`
commands of the base daemon.  It is a port of the battery half of the
reference `gaokun-power` driver
(`platform/Gaokun3/vendor/drivers/gaokun-power` in the EwokOS kernel tree);
the RTC half of that reference is `../rtc`.

It is installed as `/drivers/matebook/powerd` and replaces
`/drivers/8gen3/powerd`.

## Client contract

Identical to `system/drivers/powerd` and `3rd/robokala/drivers/powerd`:

| Access | Behaviour |
| --- | --- |
| `read()` | 3 bytes: `byte0 = battery present, byte1 = charging, byte2 = capacity percent`; a shorter request is honoured and never overrun |
| `devcmd ... status` | the cached sample (battery, adapter, charge state, voltage, current) plus the EC diagnostics; no I2C |
| `devcmd ... reboot` / `shutdown` | PSCI `SYSTEM_RESET` / `SYSTEM_OFF` (uid <= 1 only) |

A sample that failed or is older than six seconds reads `[0,0,0]` - the
same "no battery" bytes the base daemon answers on a board without a gauge,
and the only way this 3-byte protocol can say "unknown".  A dead poller must
not leave an old percentage looking like a fresh one.  How that is drawn is
up to the client: the gaokun3 desktop shows it as 0%, so **0% on screen
means "no fresh sample"**, not "empty battery" - check `devcmd
/dev/power0 status` and the `matebook-powerd:` lines in `/boot.log`.

```text
@/bin/ipcserv /drivers/matebook/powerd      /dev/power0
```

No ADSP firmware is involved; `adspas` is not needed for this driver.

## Hardware

| Item | gaokun3 |
| --- | --- |
| Battery gauge / charger | Huawei EC, a microcontroller that owns the battery; no PMIC fuel gauge is read |
| Bus | I2C15 (`QUP1 SE7` in the device tree), 7-bit address `0x38` |
| Pads | TLMM GPIO36 = SDA, GPIO37 = SCL, open-drain, 2 mA with pull-ups |
| EC enable | TLMM GPIO173, held high; it is never pulsed low |
| Battery handshake | TLMM GPIO41, raised only when the EC asks for initialization |
| Registers | `0x81` adapter/presence, `0x82` charge state, `0x90..0x9d` the 14-byte battery block |

The driver maps **only TLMM** (`0x0f100000`, at VA `0x58200000`, the slot
`himaxd` uses for the same window) and bit-bangs the bus: it does not
program the GENI serial engine, DMA, GCC or a DSP.  The pads are switched to
plain GPIO function and only ever driven low or released.

## Protocol

Each EC register query is `02 80 01 <reg>`, then a repeated START and a
three-byte response.  The status byte must be zero; the length byte is
unreliable and ignored.  Words are read byte by byte, little endian, with a
2.5 ms pause between transactions.

One sample reads `0x81` (bit 0 = adapter, bit 1 = battery present), `0x82`
and the 14-byte block at `0x90`, then reads `0x81` and `0x82` again: a plug
or charge transition in the middle of the byte-wise read throws the whole
sample away instead of publishing one status assembled from two states.
Percent is 0..100, voltage is mV and current is signed mA (positive while
charging, as captured on the reference device).  A percentage above 100 or a
voltage outside 2500..20000 mV is rejected.  Without a battery only `0x81`
is read.

If GPIO41 says battery initialization is due, it is raised and command
`02 B2 01 90` is sent once; a failed initialization is retried on a later
poll.  That is the community `_STA` fix: the battery is not reinitialized on
every read.

The I2C master (`gaokun_i2c.c`, unchanged from the reference) has a 100 ms
whole-transaction deadline and a 25 ms clock-stretch deadline, plus a
bounded cleanup STOP; the poll loops are capped as well, so a stalled clock
cannot hang the daemon.  A bus that is already low is released without a
forced STOP or recovery pulses.  NACK, busy and timeout are distinct
(`io=-2/-3/-1`).

## Software chain

1. `powerd.c main` mounts `/dev/power0` and registers the IPC service before
   any pad is driven.  `ipcserv` returns as soon as the service is up, so a
   bus access that hangs this daemon cannot stall `init.rd` - on a board
   with no serial console that would be an unrecoverable black screen.
2. Every two seconds (`loop_step`) `gaokun_power_poll()` opens the transport
   (first step only: map TLMM, enable the EC, configure the pads), runs the
   battery handshake when it is due, and takes one sample into the cache.
   This is the only place the EC is touched; `read` and `cmd` look at the
   cache only, so no I2C runs in an IPC handler.
3. Errors log the last command, register, transport error and EC status on
   the first three failures and then on powers of two.  Successes log the
   first sample, the recovery and every adapter or charge-state change.

## Differences from the reference

| Aspect | reference `power.drv` | this driver |
| --- | --- | --- |
| Interface | `power_class` service via devmgr (`power_get_status`, `power_set_rtc_time`) | `/dev/power0`: 3-byte `read()`, `status`, `reboot`, `shutdown` |
| Status fields | the full `power_status_s` (ready, state, capacity, voltage, current, ...) | the same values in `status`; `read()` carries present / charging / capacity |
| Locking | cache mutex with `try_lock` in the service handler | none: single-task vdevice, `loop_step` and the IPC handlers share one thread |
| TLMM | identity mapping installed by the vendor service at launch | `SYS_MEM_MAP` at VA `0x58200000` |
| Time | `OSSysCtrlGetMonoTime`, `OSSelfNanoSleep`, busy-wait | `kernel_tic_nsec()`, `usleep()`, `kernel_tic_spin_until()` |
| RTC | same daemon (`gaokun_rtc.c`) | separate daemon: `../rtc` |
| Process model | registered driver with a 2 s main loop | vdevice daemon, 2 s `loop_step` |

The EC protocol (`gaokun_ec.c`), the I2C master (`gaokun_i2c.c`) and the
board transport (`gaokun_ec_hw.c`) are the reference's, unchanged apart from
the host calls.

## Build, install, run

```sh
cd hardwares/qcom/8gen3/3rd/matebook
make                      # every driver listed in the top-level Makefile
# or just this one:
make -C drivers/powerd
# -> build/drivers/matebook/powerd
```

`aarch64-none-elf-gcc` must be on `PATH` (or under `.toolchain/*/bin` in the
repo root), and the 8gen3 system SDK must already be built
(`system/build_aarch64/8gen3/{include,lib/libewoksys.a}`, from
`make -C hardwares/qcom/8gen3/system x`).

Install the binary into the staged rootfs next to the board's other
producers and swap the base daemon's line.  Both
`system/etc/basic/init.rd` and `system/etc/xwin/init.rd` carry the
commented alternative next to it:

**Mind which rootfs and which `init.rd` the flashed image is made from**
(details in `../rtc/README.md`): the binary has to be in
`system/build_aarch64/drivers/matebook/` and the line has to be active in
`system/build_aarch64/etc/init.rd`.  An image built while the base daemon is
still the one started shows 0% exactly as before - the new driver is then
simply not on the card.

```sh
# from hardwares/qcom/8gen3/3rd/matebook
cp build/drivers/matebook/powerd ../../system/build_aarch64/drivers/matebook/powerd
```

If the rootfs has not been `final`ised yet, install into
`../../system/build_aarch64/8gen3/rootfs/drivers/matebook/` instead; `make
final` in `system/` carries it over.

```text
#@/bin/ipcserv /drivers/8gen3/powerd        /dev/power0
@/bin/ipcserv /drivers/matebook/powerd      /dev/power0
```

## Verification

Host tests, no hardware (`make -C drivers/powerd test` or `sh
tests/run.sh`):

- `tests/gaokun_i2c_test.c` - the I2C master at the wire level (ported from
  the reference): START and repeated START placement, the bytes on the SCL
  rising edges, ACK/NACK at every phase, the final NACK, a busy bus, clock
  stretching and both deadlines.
- `tests/gaokun_ec_test.c` - the EC decode (signed values, zero percent,
  adapter and charge transitions, every partial-read failure, EC errors,
  plausibility bounds), the cache (stale and failed samples, readers start
  no transfer), the failure log rate limit and the `/dev/power0` bytes.

On the device:

```text
/drivers/matebook/powerd --sample 20     # poll the EC for 20 s, print every sample
devcmd /dev/power0 status
cat /dev/power0                          # three bytes: present, charging, percent
```

A healthy sample logs `matebook-powerd: present=1 ac=1 state=charging
cap=63% mv=7700 ma=500`; `status` shows the same line as
`battery=yes ac=yes charging=yes capacity=63% state=charging
voltage=7.700V current=500mA` over the `ec:` diagnostics.

`--sample` mounts nothing but drives the same pads: stop a running `powerd`
first, two masters must not share the bus.

## Bring-up notes

**This build has not been run on a MateBook.**  It was cross-compiled and
checked by the host suites above.  The protocol, the I2C master and the pad
sequence are the reference's, unchanged, and the reference EC path is
recorded as working on the device (reference revision `b1c7b615`, 2026-11-19:
battery percentage and charge state correct, adapter changes seen at +500 mA
charging and -705 mA discharging).  What differs is only the hosting:
`SYS_MEM_MAP` instead of the vendor mapping, and the ewoksys clocks.

The TW220 notes in `3rd/robokala/drivers/powerd/README.md` describe that
board: "SPMI writes wedge the bus" and "SID6 never answers" are findings
about the TW220's PMICs, and this driver does not use SPMI at all - it reads
the EC over GPIO bit-bang.

## References

Ported from `gaokun_ec.c`, `gaokun_ec_hw.c`, `gaokun_i2c.c` and
`gaokun_power.c` of the reference `gaokun-power` driver
(`platform/Gaokun3/vendor/drivers/gaokun-power` in the EwokOS kernel tree),
as of reference revision `b1c7b615296bb608eff08639e48ee778e44f8a45`, the
commit that last changed them.  Register and protocol definitions there are
adapted from Pengyu Luo's GPL-2.0-only Linux drivers
([huawei-gaokun-ec.c](https://github.com/torvalds/linux/blob/4405c18c95d2d0f99f6c581ef0ee8591a1aa6ccd/drivers/platform/arm64/huawei-gaokun-ec.c),
[huawei-gaokun-battery.c](https://github.com/torvalds/linux/blob/4405c18c95d2d0f99f6c581ef0ee8591a1aa6ccd/drivers/power/supply/huawei-gaokun-battery.c));
see the reference README for the fixed revisions.

## Not implemented

- Smart charging configuration (charge thresholds).
- EC event interrupts: the EC is polled, no GPIO IRQ is taken.
- Lid actions, power key, display sleep and system suspend.  The TW220
  daemon in `3rd/robokala` has those for that board; the MateBook still
  only has `reboot` / `shutdown`.
