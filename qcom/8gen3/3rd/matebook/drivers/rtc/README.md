# Huawei MateBook E Go (gaokun3) RTC wall-clock driver

`rtc` keeps the gaokun3 wall clock on battery-backed hardware: the PMK8350
RTC second counter plus the Unix-time offset stored in the same PMIC's
SDAM6.  It is a port of the RTC half of the reference `gaokun-power` driver
(`platform/Gaokun3/vendor/drivers/gaokun-power` in the EwokOS kernel tree);
the battery half of that reference is `../powerd`.

It is installed as `/drivers/matebook/rtc` and owns `/dev/time`.

## Client contract

EwokOS has no kernel RTC timestamp: `settimeofday()` and `clock_settime()`
return `ENOSYS`, and the wall clock is whatever daemon answers on
`/dev/time`.  libc's `gettimeofday()` polls it with `dev_cntl` command 0 and
caches the reply for ten minutes.  `timed`
(`system/network/drivers/timed`) answers that call with NTP time; this
driver answers it with the **same protocol** from the RTC, so `date`, TLS
and file times are right at boot with no network:

| `dev_cntl` command | reply |
| --- | --- |
| 0 | `-1` while the clock has never been set, otherwise `(0, unix seconds)` |

**It replaces `timed`, it is not a companion**: both publish `/dev/time` and
only the first one to mount the node runs.  There is no NTP client here; use
`timed` instead of `rtc` where network time is wanted.

```text
devcmd /dev/time help
devcmd /dev/time status
devcmd /dev/time set 1733747696                     # unix seconds
devcmd /dev/time set 2024-12-09 12:34:56            # local time
```

`set` is root-gated (uid <= 1, like `powerd`'s `reboot`/`shutdown`).  A
calendar date is local time in the daemon's `TZ` (the one exported in
init.rd), the same instant `date` prints for it; `status` shows the clock as
unix, UTC and local time next to the two report lines of the RTC core.

## Hardware

| Item | gaokun3 |
| --- | --- |
| RTC | PMK8350 (SID 0), peripheral `0x61`: second count at `0x48`, control at `0x46` (bit 7 = enabled) |
| Unix offset | PMK8350 SDAM6, peripheral `0x85`, register `0xbc` - the place Linux `rtc-pm8xxx.c` keeps it |
| SPMI arbiter (v5) | core `0x0c440000` (VA `0x5a080000`), config `0x0c40a000` (`0x5a0c0000`), observer `0x0e600000` (`0x5a100000`) |
| Command channel | `0x0c600000 + 0x10000 * apid` (VA `0x5a140000`), one channel per APID, `0x80` bytes |
| Channel discovery | APID map at core `+0x900`, ownership at config `+0x700`, both scanned at runtime: the map is reprogrammed per boot, so nothing is hardcoded |

All four windows are mapped with `SYS_MEM_MAP` (Device-nGnRnE) at the
virtual addresses the reference and the TW220 power daemon
(`3rd/robokala/drivers/powerd/power_pmu.c`) use.

## Software chain

0. `rtc.c main` mounts `/dev/time` and registers the IPC service before any
   register is touched; the probe below runs in the first `loop_step`.
   `ipcserv` returns as soon as the service is up, so an arbiter access that
   hangs this daemon cannot stall `init.rd` - on a board with no serial
   console that would be an unrecoverable black screen.
1. Map the three read windows, read the arbiter version and feature
   registers, and scan the APID table for the RTC and SDAM peripherals
   (`gaokun_rtc.c: gaokun_rtc_discover`).  Observer reads work on any
   channel; a write needs an EE0-owned one, so the SDAM command window is
   mapped at the EE0 SDAM APID and only then.
2. Prove the counter is advancing: two reads one second apart
   (`gaokun_rtc_probe`).  A count is read twice (32-bit, then the low byte
   again) and retried when it rolled over in between.
3. Read control, count and offset.  A date outside 2020-01-01 ..
   2100-01-01 is not a date: the stage is `sdam-unset` and nothing is
   published.
4. Seed the published clock from that date.  Nothing is written here - the
   counter keeps running and the stored offset already describes the day.
5. Every two seconds (`loop_step`) the core re-reads the hardware after
   60 polls (two minutes) and every five polls while something is pending.
   The published clock is the authority: when it disagrees with the RTC by
   30 seconds or more, the SDAM6 offset is rewritten to match it.  The
   counter itself is never written.
6. `set` moves the clock at once and rewrites the offset, then reads it
   back.  A write or readback that fails leaves the retry pending (`set`
   answers "RTC not persisted yet, retrying"); a `set` that cannot reach
   the hardware at all still moves the clock.

Every SPMI command is bounded (1000 status polls, 10 us apart), and every
access is to a channel found in the APID table at runtime.  A dead bus
reports a stage name instead of hanging.

## Differences from the reference

| Aspect | reference `power.drv` | this driver |
| --- | --- | --- |
| Clock | kernel RTC timestamp (`OSSysCtrlGet/SetRtcTimestamp`), seeded into the kernel | the daemon's own clock published on `/dev/time`; EwokOS has no kernel RTC timestamp |
| Set path | `power_class` `power_set_rtc_time` (used by Settings) | `devcmd /dev/time set ...` (uid <= 1) |
| Locking | spinlock: IPC thread beside the poller thread | none: single-task vdevice, `loop_step` and the IPC handlers share one thread |
| Unset SDAM6 | EFI loader captures Qualcomm's `RTCInfo` variable before `ExitBootServices`; the offset is recovered and migrated to SDAM6 | not available: the 8gen3 loader (`efi/main.c`) does not capture it, so the stage stays `sdam-unset` until the first `set` |
| MMIO mapping | systemd `map_physical_at` | `SYS_MEM_MAP`, same virtual addresses |
| Delays | busy-wait on `CNTVCT_EL0`, `OSSelfNanoSleep` above 200 us | `kernel_tic_spin_until()` on the same counter, `usleep()` above 200 us |
| Battery | same daemon (`gaokun_power.c`) | separate daemon: `../powerd` |

## Build, install, run

```sh
cd hardwares/qcom/8gen3/3rd/matebook
make                      # every driver listed in the top-level Makefile
# or just this one:
make -C drivers/rtc
# -> build/drivers/matebook/rtc
```

`aarch64-none-elf-gcc` must be on `PATH` (or under `.toolchain/*/bin` in the
repo root), and the 8gen3 system SDK must already be built
(`system/build_aarch64/8gen3/{include,lib/libewoksys.a}`, from
`make -C hardwares/qcom/8gen3/system x`).

Install the binary into the staged rootfs next to the board's other
producers and swap the `timed` line.  `system/etc/xwin/init.rd` carries the
commented alternative next to it.

**Mind which rootfs and which `init.rd` the flashed image is made from.**
`tools/make_q8b_sd_image.py` packs `system/build_aarch64/` as it stands
(`tools/make_q8b_kuda_image.sh --skip-build` does the same).  So the binary
has to be in that directory and the line has to be active in
`system/build_aarch64/etc/init.rd` itself: leaving the line commented in the
source profile, or only building the driver, produces an image in which the
daemon is never started - the clock then stays at 0 (`08:00:00` with
`TZ=CST-8`), exactly as before.

```sh
# from hardwares/qcom/8gen3/3rd/matebook
cp build/drivers/matebook/rtc ../../system/build_aarch64/drivers/matebook/rtc
```

If the rootfs has not been `final`ised yet, install into
`../../system/build_aarch64/8gen3/rootfs/drivers/matebook/` instead; `make
final` in `system/` carries it over.  Note that `make x` re-copies
`system/etc/xwin/.` over the staged `etc/`, which drops edits made to the
staged `init.rd` by hand.

```text
#@/bin/ipcserv /drivers/timed
@/bin/ipcserv /drivers/matebook/rtc /dev/time
```

Start it early: every process that calls `gettimeofday()` before the clock
is set has to retry (libc does, every five seconds while unsynced).  The
MateBook has no wired UART, so the bring-up log is the `slog()` stream
(`/dev/log`; the `bootlog` driver persists it to `/boot.log`).

## Verification

Host tests, no hardware (`make -C drivers/rtc test` or `sh tests/run.sh`):

- `tests/gaokun_rtc_test.c` - the core against a register-level model of
  the arbiter, RTC and SDAM6: seeding, `set` and persistence across a
  reboot, an unset offset, every map/discovery/SPMI failure stage, foreign
  channel ownership, a stopped or disabled RTC, counter rollover, write and
  readback failures, the retry cadence and the drift window.
- `tests/rtc_time_test.c` - the strict calendar parser and the formatter,
  including century leap years and round trips.

On the device a healthy boot logs:

```text
matebook-rtc: PMK8350 ready rtc_apid=N sdam_apid=M offset=0x........ unix=...
```

and `devcmd /dev/time status` answers with `unix=... utc=... local=...`
followed by `stage=ready ...` and `hw=1 ...`.  A first boot on a machine
whose SDAM6 was never initialised logs `SDAM6 offset does not describe a
valid date` and `stage=sdam-unset`: set the time once, and the offset stays
stored from then on.

## Bring-up notes

**This build has not been run on a MateBook.**  It was cross-compiled and
checked by the host suites above; the hardware sequences themselves are the
reference's, unchanged, and the reference RTC path is recorded as working on
the device (reference commit `04350bce`, "gaokun3:rtc ok").  What differs on
the wire is only the hosting: `SYS_MEM_MAP` instead of the systemd mapper,
and the ewoksys clocks.

Known gap on this side: without the loader's `RTCInfo` capture a never-set
SDAM6 stays unset until the first `set`.  Porting
`platform/Gaokun3/board/efi/rtc_capture.h` into `efi/main.c` (the record
goes to byte `0x100` of the GOP information page at `0x8efff000`) and
restoring the core's fallback would make that first boot automatic; that
touches the loader shared by every 8gen3 board, so it is left out here.

This is a gaokun3 driver, not an 8gen3 one.  The TW220 bring-up
(`3rd/robokala/drivers/powerd/README.md`) found that RW-window writes to
some of that board's PMIC channels wedge its SPMI bus; which channels are
safe to write was never mapped there, so do not run `set` on a TW220.

## References

Ported from `gaokun_rtc.c` and `gaokun_rtc_hw.c` of the reference
`gaokun-power` driver (`platform/Gaokun3/vendor/drivers/gaokun-power` in the
EwokOS kernel tree), as of reference revision
`04350bceff0a2ecb389a2f06b5b1a31fa96af153`, the commit that last changed
both files.  The reference README lists its own sources; the register layout
and the SDAM6 offset are those of Linux
[rtc-pm8xxx.c](https://github.com/torvalds/linux/blob/master/drivers/rtc/rtc-pm8xxx.c).

## Not implemented

- NTP.  Run `timed` instead where network time is available.
- Alarm / wake timers of the PMIC RTC.
- The EFI `RTCInfo` recovery (see above).

One limit is inherited rather than chosen: the `/dev/time` reply carries
the second count as a 32-bit integer (libc's `proto_read_int()`), exactly
as with `timed`, so 2038-01-19 03:14:07 UTC is the latest date that can be
published.  `set` refuses anything later, and a clock beyond it (stored by
another OS) is reported as unset instead of truncated.
