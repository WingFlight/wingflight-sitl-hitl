# Flying SITL with a USB Joystick/Gamepad

This documents [sitl/joystick_rc.py](../sitl/joystick_rc.py), a
tool that reads a USB joystick/gamepad and feeds it into Wingflight `TARGET=SITL`
as live RC input, with a small GUI for binding axes/buttons/hats to RC channels.

It belongs to `sitl/launch.ps1`. The flight simulator in the browser ([gui.md](gui.md),
`.\fly.ps1`) reads radios and gamepads itself and does not need it.

It complements [tests/sitl-rc-check.ps1](../tests/sitl-rc-check.ps1) (which
drives scripted RC test sequences for validation) — this tool is for interactive,
manual "hands on sticks" flying of SITL.

## How it works

SITL's `DEFAULT_RX_FEATURE` is `FEATURE_RX_MSP` (see
[src/main/target/SITL/target.h](https://github.com/WingFlight/rotorflight-firmware/blob/sitl/src/main/target/SITL/target.h)), so RC input
is expected over MSP (`MSP_SET_RAW_RC`) on the same TCP MSP port used by
`sitl-rc-check.ps1` (auto-detected, typically `5760` or `5761`). The tool opens a
persistent TCP connection to that port and streams the joystick state as an
`MSP_SET_RAW_RC` frame continuously (50 Hz by default) while its window is open.

## Requirements

- Python 3.
- [pygame](https://www.pygame.org/) for joystick input (SDL2) and the mapping GUI.
  `setup-sitl.ps1` installs it into `work/venv` from
  [sitl/requirements.txt](../sitl/requirements.txt), and the launcher's
  `-Joystick` switch runs this script from that venv.
- A SITL build (`setup-sitl.ps1`) and a USB joystick/gamepad plugged in.

## Usage

1. Start SITL (`.\sitl\launch.ps1`, or let the tool connect once you start it
   manually — it retries the connection every second).
2. Run the bridge:

   ```powershell
   work\venv\Scripts\python sitl\joystick_rc.py
   ```

   (or let `.\setup-sitl.ps1 -Joystick` / `sitl\launch.ps1 -Joystick` start it
   for you.) The mapping is saved to `work/joystick-mapping.json`.

3. In the GUI, click **bind** next to a channel row, then move the axis / press the
   button / tap the hat you want assigned to that channel — it binds automatically
   and exits bind mode. While it is listening, the banner under the header names the
   channel being bound and shows how far the axis it can see still has to travel;
   `Esc` cancels.
4. Use **invert** on a row to invert an assigned axis, **clear** to unassign it, and
   **Save**/**Load** to persist/restore the mapping. Every action is confirmed in that
   same banner (and on stdout), and the header chip next to the mapping file name
   reads `unsaved changes` until you save.
5. Each channel row shows its live output in microseconds (1000-2000) plus the raw
   value of the control driving it. Throttle fills from the left, the centred
   channels fill out from the middle, so a centred stick is obvious at a glance.

The GUI also flags mapping problems as you work:

| Row shows | Meaning |
|---|---|
| `unassigned` | Nothing bound; the channel holds its default (1000 us throttle, 1500 us otherwise) |
| `Axis 9 - missing` (red) | The saved binding needs a control the current device doesn't have — rebind it |
| `shared` (amber) | Two or more channels are driven by the same control |

Keyboard shortcuts: arrow keys select a row, `Enter` binds it, `I` inverts, `Del`
clears, `F2` saves, `F3` loads, `[` / `]` switch device, `Esc` cancels a bind and
`Ctrl+Q` quits.

Useful flags:

| Flag | Meaning |
|---|---|
| `--list-joysticks` | List detected joysticks/gamepads (index, name, axes/buttons/hats, GUID) and exit |
| `--joystick N\|NAME` | Use joystick index `N`, or the first device whose name contains `NAME` (case-insensitive, e.g. `--joystick frsky`). Default: the device named in the mapping file, else index `0` |
| `--channels N` | Number of RC channels to send/show, 4-18 (default `8`) |
| `--mapping PATH` | Mapping JSON file to load/save (default `work/joystick-mapping.json`, gitignored — it's per-user hardware config) |
| `--host` / `--port` / `--port-candidates` | Override MSP connection target (same auto-detect ports as `sitl-rc-check.ps1`) |
| `--rate` | RC frame send rate in Hz (default `50`) |

On exit, the tool sends a few neutral RC frames (throttle low, everything else
centered) before closing the connection.

### Several devices enumerate as joysticks

Many USB gadgets (3Dconnexion drivers, keyboard/mouse emulators, radios in
"joystick" mode) show up as joysticks, so index `0` isn't always the right one.
To pick one:

- Pass `--joystick <name part>` (e.g. `--joystick frsky`). The launcher takes the
  same thing as `-JoystickDevice frsky`.
- Or use the **<** / **>** buttons at the top right of the window to cycle
  through devices; the header shows the active device and its axis/button/hat
  count, and warns when the loaded mapping doesn't fit it. **Save** writes the device name into the mapping file, and
  later runs pick that device automatically.

Mappings store control indices, so rebind channels after switching to a
different device. Unplugging or replugging devices while the tool is running is
handled; it stays on the same device if that device is still connected.

The joystick is read even when the tool's window isn't focused (for example
while FlightGear has focus).

## Channel order (important)

RC channels are sent in the exact order the firmware's default `rcmap`
(`"AETR1234"`, see `parseRcChannels()` in
[src/main/rx/rx.c](https://github.com/WingFlight/rotorflight-firmware/blob/sitl/src/main/rx/rx.c)) expects them: **Roll, Pitch, Throttle,
Yaw, AUX1, AUX2, ...**. This is *not* the same order as the `Roll/Pitch/Yaw/.../
Throttle` argument order used internally by `sitl-rc-check.ps1`'s helper
functions — do not copy that script's channel ordering when writing new tools
against `MSP_SET_RAW_RC`; use the payload order documented above.

## Mapping an AUX channel to arm

The joystick tool only maps physical controls to RC channel values — arming still
works exactly like it does with a real transmitter: assign a button/switch to an
AUX channel here, then configure that AUX channel as the arm switch with the usual
CLI `aux` command (see [Modes.md](https://github.com/WingFlight/rotorflight-firmware/blob/sitl/docs/Modes.md)), e.g.:

```
aux 0 0 4 1800 2100
```

(range on AUX1 arms `BOXARM`). Bind a joystick button to `AUX1` in the GUI so it
toggles into that range.

## Limitations

- Analog axes and buttons/hats are supported; there is no rumble/force-feedback
  and no calibration curve editor beyond invert + deadband.
- Only one joystick is read at a time (`--joystick` selects which one).
- The mapping file is plain JSON and per-user; it's gitignored rather than
  committed, since it's tied to a specific piece of hardware.
