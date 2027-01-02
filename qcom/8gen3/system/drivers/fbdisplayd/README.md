# 8gen3 display daemon (TW220 AMOLED + gaokun3 backlight)

`system/drivers/fbdisplayd` owns `/dev/disp0`: it blits the compositor into
the UEFI GOP scan-out and exposes the panel's power/brightness commands on
`devcmd`.  The same binary serves the TW220 (Robo & Kala) and gaokun3
(Huawei MateBook E Go) variants.  The firmware board model
(`sys_info.machine`, from the DTB `/model` or SMBIOS product name) selects
the panel backend once at startup:

| `sys_info.machine` contains (case-insensitive) | backend | `dev.cmd` |
| --- | --- | --- |
| `gaokun` or `matebook` | `gaokun_backlight.c` | `brightness [0-255]`, `sleep`, `wake`, `panel`, `help` |
| anything else | `dsi_panel.c` (TW220 RM69380) | unchanged TW220 commands |

TW220 behaviour is therefore untouched: it keeps its DSI command-DMA /
DCS sleep-in/out and 11-bit WRDISBV path.  gaokun3 never touches that path.

## gaokun3 backlight

Ported from the TranquilOS q8b-display driver
(`platform/RadxaQ8B/vendor/drivers/q8b-display/gaokun_backlight.c`,
commit `d28d2bf1` "q8b-display: add gaokun3 backlight control").

Hardware:

- DSI0 `0x0ae94000` and DSI1 `0x0ae96000` are mapped together as a `0x3000`
  window at VA `0x58300000` (`DSI1 = base + 0x2000`).  Both bonded links get
  the same command.
- TLMM `0x0f100000` is mapped at VA `0x58200000`.  GPIO0 is BL_EN: CTL at
  offset 0, IO at offset 4, function GPIO, 2 mA, no pull, push-pull; the IO
  output bit gates the backlight.
- Brightness is a 12-bit DCS `0x51` write, sent through the DSI 6G
  controller's TPG FIFO (two 32-bit words: `0xc0390003` header + a payload
  word `{0x51, high nibble, low byte, 0xff}`).  The video-mode links, DPU
  and GOP scan-out are left running; no DMA buffer is allocated and WRCTRLD
  is not sent.
- `SYS_MEM_MAP` provides the device windows (the reference used systemd's
  physical mapper); delays use `usleep()` and logs use `slog()`.
- `dev.cmd` brightness is the ewokos 0..255 contract used by QuickPanel:
  raw = `(level * 4095 + 127) / 255`.  The original 0..100 percent API is
  kept as `gaokun_backlight_set_percent()` for parity; 60% equals 153/255
  and raw `0x999`, the boot default.

State and sleep:

- Boot (`gaokun_backlight_boot()`): map and check both DSI links show
  `DSI_CTRL_ENABLE`, configure GPIO0, apply the 60% default and enable BL_EN.
- `brightness 0` powers BL_EN off and records level 0; a later non-zero
  level sends DCS `0x51` and enables BL_EN again unless the panel is asleep.
- `sleep` only gates BL_EN off (the saved brightness is kept).  `wake`
  re-sends the saved brightness and enables BL_EN; with saved level 0 the
  backlight stays off.
- On the power-key path, `3rd/matebook/drivers/keysd` sends
  `/dev/x sleep`, waits 50 ms for xserverd's black frame, then sends
  `/dev/disp0 sleep`; on wake it sends `/dev/disp0 wake` before
  `/dev/x wake`.

Files:

- `gaokun_backlight.c` / `.h`: hardware path, boot hook and `dev.cmd`
- `gaokun_backlight_proto.h`: pure brightness scaling and FIFO packet words,
  shared with the host test
- `tests/`: host test for the 0..255 / percent mappings and packet bytes

Verification:

```sh
make -C hardwares/qcom/8gen3/system/drivers/fbdisplayd
make -C hardwares/qcom/8gen3/system/drivers/fbdisplayd test
```

The cross-build needs `aarch64-none-elf-gcc` and the built 8gen3 system SDK
(`system/build_aarch64/8gen3`).  The host test runs without hardware or a
cross compiler.  This ewokos port is cross-compiled and host-tested; the
register sequence, DCS payload and GPIO wiring are unchanged from the
reference, but it has not been run on a gaokun3 device in this change.
