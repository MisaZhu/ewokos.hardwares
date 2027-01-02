# Huawei MateBook E Go (gaokun3) power + volume key daemon

`keysd` is the gaokun3 SPMI key reader.  It is a port of the key half of the
reference `gaokun-input` driver
(`platform/Gaokun3/vendor/drivers/gaokun-input/gaokun_keys.c`): the three
physical keys are read through the SPMI PMIC arbiter's observer channels, so
no interrupt or write-ownership setup is needed.

It is installed as `/drivers/matebook/keysd` and owns `/dev/keys0`.

## Keys and hardware

| Key | Source | Register | Bit | Polarity |
| --- | --- | --- | --- | --- |
| power | PMK8280 PON, PPID `0x013` | `RT_STS` + `0x10` | 7 (`KPDPWR`) | 1 = pressed |
| volume down | PMK8280 PON, PPID `0x013` | `RT_STS` + `0x10` | 6 (`RESIN`) | 1 = pressed |
| volume up | PMC8280_1 GPIO6, PPID `0x18D` | `RT_STS` + `0x10` | 0 | 0 = pressed (active low) |

The APID for each PPID is discovered from the SPMI v5 APID map at runtime
(`core+0x900`, `cfg+0x700`), preferring the EE0-owned entry; the reference
uses the same rule because the map shifts between boots.  Every observer read
is bounded (200 polls of 5 us) and a failed read backs off 50 ms.  A missing
APID is retried every 1000 polls.

The main loop polls every 2 ms and reports a state change only after it has
been stable for 20 ms.  A key held at driver start produces a normal press
event (initial states seed `raw` but not `stable`/`reported`), exactly like
the reference.

## Actions

ewokos has no system-wide `KEY_POWER` / `KEY_VOLUMEUP` / `KEY_VOLUMEDOWN`
key policy (keydef.h defines no volume codes), so `keysd` applies the
reference input.drv Windowmgr/mmimgr actions itself:

| Input | Action |
| --- | --- |
| volume up / down | `/dev/sound0` volume +-5% through `CTRL_SND_GET_VOLUME` / `CTRL_SND_SET_VOLUME` (clamped to 0..100) |
| power, 100 ms .. 3 s | toggle display sleep/wake: `devcmd /dev/x sleep` / `wake` (xserverd); also `devcmd /dev/disp0 sleep` / `wake` to gate/restore the gaokun3 backlight (50 ms after the black frame on sleep, before xserverd on wake) |
| power, held 3 s | `devcmd /dev/power0 shutdown` (PSCI SYSTEM_OFF) |

The reference toggled its lock screen on a short power press; ewokos has no
lock screen, so the same short press toggles display sleep through xserverd
(the policy the TW220 `3rd/robokala` powerd already uses).  Long press
shutdown is also from that daemon.  Volume keys act on every debounced press
(no auto-repeat).

On gaokun3 the `/dev/x` blank is followed by `/dev/disp0 sleep`, which turns
the backlight off through TLMM GPIO0 (the gaokun3 backlight driver in
`system/drivers/fbdisplayd/gaokun_backlight.c`; see the fbdisplayd README).
Wake restores the same brightness and enables BL_EN before xserverd resumes
compositing.  Both `/dev/disp0` calls are best-effort: a missing or older
display daemon only logs, the key still toggles xserverd sleep/wake.

## Client contract: `/dev/keys0`

- `read()` returns one 16-byte `gaokun_key_event_t` per call from a 32-entry
  queue:

  ```c
  typedef struct {
      uint32_t code;       /* 114 volume-down, 115 volume-up, 116 power */
      uint32_t pressed;    /* 1 press, 0 release */
      uint32_t sequence;   /* 1-based event counter */
      uint32_t time_ms;    /* kernel_tic_ms(0) at the event */
  } gaokun_key_event_t;
  ```

  The queue is diagnostic/future-UI: the actions above are already applied
  by the daemon.  When empty `read()` returns `VFS_ERR_RETRY` and
  `check_poll_events()` reports `VFS_EVT_RD` while events are pending.
- `devcmd /dev/keys0 status` - key state, APIDs, volume, sleep state and
  counters, no SPMI access.
- `devcmd /dev/keys0 volup` / `voldown` - drive the same volume path as the
  key (bring-up test without pressing the hardware).

## Build, install, run

```sh
cd hardwares/qcom/8gen3/3rd/matebook
make                      # every driver listed in the top-level Makefile
# or just this one:
make -C drivers/keysd     # -> build/drivers/matebook/keysd
```

`aarch64-none-elf-gcc` must be on `PATH`, and the 8gen3 system SDK must be
built (`make -C hardwares/qcom/8gen3/system basic`).  Install the binary
into the staged rootfs and activate the commented line next to the soundd
block in both `system/etc/basic/init.rd` and `system/etc/xwin/init.rd`:

```text
#@/bin/ipcserv /drivers/matebook/keysd       /dev/keys0
```

(Uncomment it; both profiles already carry the line.  The usual install
caveat applies: the binary has to be in
`system/build_aarch64/drivers/matebook/keysd` and the line active in the
`init.rd` the flashed image is built from.)

## Verification

Host tests, no hardware (`make -C drivers/keysd test` or `sh tests/run.sh`):

- `tests/gaokun_keys_test.c` is the reference `test_gaokun_keys.c` adapted
  to the ewokos event callback.  It models the SPMI APID map, observer
  channels and status/error bits and checks: APID discovery preferring the
  EE0 owner, 20 ms debounce, both polarities, simultaneous keys, bounce
  rejection, a key held at start, read-error backoff, status errors that
  preserve a pressed state, and APID/map retry.  86 checks.

Not covered by host tests: the three actions (they call `/dev/sound0`,
`/dev/x` and `/dev/power0` through dev_cntl/dev_cmd) and the real SPMI
timing.

On the device:

```text
devcmd /dev/keys0 status
devcmd /dev/keys0 volup
devcmd /dev/keys0 voldown
keysprobe            # /bin/keysprobe: print status then every key event
keysprobe 10         # stop after 10 events
```

**This build has not been run on a MateBook.**  The SPMI addresses, APID
discovery, register bits, debounce and error policy are the reference's,
unchanged; only the hosting changed (SYS_MEM_MAP at the reference VAs,
ewoksys clocks and the direct actions above).

## Not implemented

- SPMI interrupt / PDC wakeup: polling is awake-only, so the keys do not
  wake a suspended system.
- Volume-key auto-repeat.
- Any power-key action while the display is asleep other than wake: a short
  press toggles xserverd sleep/wake and wakes the panel; the reference's
  lock screen does not exist in ewokos.

## References

Ported from `gaokun_keys.c` / `gaokun_keys_hw.c` of the reference
`gaokun-input` driver (`platform/Gaokun3/vendor/drivers/gaokun-input`),
which is GPL-2.0-only.  The action policy follows
`3rd/robokala/drivers/powerd` (display sleep toggle, 3 s shutdown).
