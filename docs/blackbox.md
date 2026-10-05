# Blackbox logging in SITL

SITL has onboard dataflash, like an FC with a flash chip, and blackbox logs to it
whenever the FC is armed. The flash is a file, `work\run\blackbox_flash.bin`, next to
`eeprom.bin`. It keeps its logs across SITL restarts and crash resets until you erase it.

Everything that works with a real FC's flash works here, through the same firmware code:

- the Configurator's **Blackbox** tab: usage bar, *Save flash to file*, *Erase flash*;
- the CLI's `flash_info`, `flash_erase` and `flash_read`;
- `blackbox_mode` (`ARMED`, `SWITCH`, `NORMAL`), `blackbox_rate_denom`, the
  `blackbox_log_*` field selection, `blackbox_rolling_erase`, and the `BLACKBOX` and
  `BLACKBOX ERASE` switch modes.

## Getting the logs

With the Configurator: *Blackbox → Save flash to file*. With nothing but the file, even
while SITL is running:

```powershell
work\venv\Scripts\python.exe sitl\extract_blackbox.py            # one .bbl per log -> work\logs\blackbox
work\venv\Scripts\python.exe sitl\extract_blackbox.py --list     # just show what is on the flash
work\venv\Scripts\python.exe sitl\extract_blackbox.py --combined # everything in one .bbl, as the Configurator saves it
```

```
2 log(s), 108.6 KiB used on ...\work\run\blackbox_flash.bin:
   1. @0x00000000     63.8 KiB  complete  sitl_20260923_213335_01.bbl
   2. @0x00010000     44.6 KiB  no end marker (still logging, or cut short)  sitl_20260923_213400_02.bbl
```

Open the `.bbl` files in [Blackbox Explorer](https://github.com/betaflight/blackbox-log-viewer).
Logs are named after their start time. SITL sets the FC's clock from the host at boot, so
logs have real timestamps in UTC; a real FC only gets the time from GPS or the Configurator.

Logs are left on the flash. Erase with the Configurator, `flash_erase` in the CLI, or by
deleting `blackbox_flash.bin` while SITL is stopped.

## Enabling it

A fresh `eeprom.bin` (`-FreshEeprom`) logs to the flash by default. An older one still
has `blackbox_device = SERIAL` from before SITL had flash. Switch it once:

```
set blackbox_device = SPIFLASH
save
```

or apply `models\presets\sitl_sensors.txt`, which also sets up the barometer and ESC
([sensors.md](sensors.md)). To stop logging, `set blackbox_device = NONE`.

GPS and the accelerometer are not in the firmware's default field set, on SITL or
on a real FC. The launcher feeds SITL a GPS, but its position and speed only reach
the log with

```
set blackbox_log_gps = ON
set blackbox_log_acc = ON
save
```

which `sitl_sensors.txt` includes (Configurator: *Blackbox*, GPS and Accelerometer).
`sitl\blackbox_log.py LOG.bbl --index N` prints how many GPS frames a log has.

## How much it records

The firmware defaults apply: the PID loop runs at 1 kHz in SITL, and
`blackbox_rate_denom = 8` logs every 8th loop, so 125 Hz, which comes to about 8 KiB/s.
The flash is 128 MiB, about 4.5 hours at that rate. For finer logs, lower the
denominator: `set blackbox_rate_denom = 1` logs at 1 kHz, about 38 KiB/s, which fills the
flash in roughly an hour.

When the flash is full, rolling erase (`blackbox_rolling_erase = ON`, the default) erases the
oldest sector and logging carries on, as on Wingflight's hardware target (`USE_FLASHFS_LOOP`).
The oldest log then loses its beginning, including the header it needs to be decoded.
`extract_blackbox.py` reads a wrapped flash in write order and skips that fragment. It
recognises a wrapped flash by the file having reached the full chip size (pass
`--chip-size` for a non-default build). Each new log starts on a fresh 64 KiB sector in
this mode, which is why the second log above is at `0x10000`. Set
`blackbox_rolling_erase = OFF` to have logging stop instead.

With `blackbox_mode = ARMED` (default), a log ends 5 s after disarming
(`blackbox_grace_period`). Stop SITL sooner and that log has no end marker. Everything up
to that point is on disk, because every write is flushed immediately, and Blackbox Explorer
reads such logs.

## How it works

`drivers/flash_file.c` in the firmware is a flash chip driver like the M25P16 one, with
file I/O where the SPI transfers would be. It emulates a 128 MiB NOR part (64 KiB sectors,
256-byte pages):

- The file holds the chip from address 0 up to the highest byte written. Everything past its
  end reads as erased (0xFF), so an empty chip is an empty file, and a full erase truncates it.
- Programming ANDs into the existing bytes, as NOR flash does: a firmware bug that writes
  the same place twice shows up as corrupt data instead of silently working.
- Each write is flushed to disk before it completes. The launchers stop SITL by killing
  it, and logs must survive that.
- Only the main loop uses it (flashfs, blackbox, MSP, CLI), so it needs no locking.

The firmware changes are on the firmware checkout's `sitl-baro-fbus-esc` branch:

- `USE_FLASH_FILE` makes `USE_FLASH_CHIP`, and with it flashfs and the blackbox FLASH
  device, available to SITL. `target.mk` builds the onboard-flash sources (`ONBOARDFLASH`).
  SITL also gets `USE_FLASHFS_LOOP` and `USE_FLASH_TOOLS`, as `STM32_UNIFIED` has them.
  `-DFLASH_FILE_SECTORS=4` (via `EXTRA_FLAGS`) builds a 256 KiB chip that fills up in
  seconds, which is how rolling erase was tested.
- The file flash registers no `flashConfig` parameter group. It has no bus to configure,
  and a newly registered group that `eeprom.bin` lacks makes the firmware reset the
  **whole** config on its next boot, which would have wiped every existing SITL setup.
- SITL seeds the RTC from the host clock in `systemInit()`.
- `flash.c`'s `flashPartitionFindByType()` definition now matches its declaration
  (`flashPartitionType_e`, not `uint8_t`). ARM builds never noticed, because
  `-fshort-enums` makes the two the same size; on x86 they conflict.

## Check

```powershell
.\tests\sitl-rc-check.ps1 -Mode blackbox -AutoStartSitl -StopSitlOnExit -FreshEeprom
```

This test erases the flash over MSP, turns the GPS and acc fields on for the flight
(not saved), arms, flies 6 s at 1800 µs with the bridge feeding GPS, and disarms. It
then checks that the flash holds a log of at least 16 KiB whose first line, read back
with `MSP_DATAFLASH_READ` as the Configurator does, is the blackbox header, and that
the log decodes with GPS frames in it (45 in 10.6 s on 2026-10-04). First result
(2026-09-23): 65 280 bytes, with a complete end marker. A full download over MSP matched
the file byte for byte. On the 256 KiB test chip, logging at 1 kHz wrapped it in 7 s and
kept going. The file stayed at 256 KiB, SITL kept its full loop rate, and the extractor's
used-size agreed with flashfs's (153 224 bytes).

## Using logs to check the physics

[blackbox-physics.md](blackbox-physics.md) compares real flight logs with the 2 m model and a SITL
flight of it, and lists what to log so future flights can be used to fit coefficients. If SITL
runs a config copied from a real airframe whose aileron servos share one signal, start the
launcher with `-AileronServos same`, or the model has no ailerons.

[blackbox-replay.md](blackbox-replay.md) replays a log's servo and motor outputs through the
model and compares its response with the logged gyro and attitude. It works on any log, from a
real aircraft or from SITL.
