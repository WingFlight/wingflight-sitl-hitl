# Wingflight SITL / HITL

Simulation tooling for [Wingflight](https://github.com/WingFlight/wingflight-firmware):
fly the real firmware against [JSBSim](https://jsbsim.sourceforge.net/) physics,
seen from an RC flying field in the browser or in
[FlightGear](https://www.flightgear.org/), and configure it from the Wingflight
Configurator.

Five aircraft models ship with it: a 2 m 3D aerobatic plane, a 90 mm EDF jet
with a thrust-vectoring nozzle, a 1.6 m STOL model with slotted flaps, and a
1 m 4D shockflyer with a gimballed motor that runs both ways, and a 1.1 m
trainer identified from real flight logs.

SITL (Software In The Loop) runs today. HITL (a real flight controller in the
loop), more aircraft models and automated test runs will be added here.

## Fly it: one command

Gets everything, compiles the firmware and opens the flight simulator in the browser. The first
time takes 5 to 10 minutes and about 2 GB of disk space on Windows, 0.4 GB on Linux.

Windows 10 or 11, in PowerShell (needs nothing installed, and no administrator):

```powershell
irm https://raw.githubusercontent.com/WingFlight/wingflight-sitl-hitl/main/quickstart.ps1 | iex
```

Linux on a PC (it asks before it installs git, make or gcc):

```sh
curl -fsSL https://raw.githubusercontent.com/WingFlight/wingflight-sitl-hitl/main/quickstart.sh | bash
```

Everything is in the folder `wingflight-sim` in your user folder (on Windows in `C:\wingflight-sim`
if the user name has letters like umlauts: the compiler fails there). To fly again, with the latest
version, start `quickstart.cmd` (Windows) or `./quickstart.sh` (Linux) there; to uninstall, delete
the folder. In a checkout of this repository the same scripts set up that checkout.

Options go behind it, e.g. `quickstart.cmd --aircraft stol` for those of `sitl/fly.py`. Its own:

| Windows | Linux | |
|---|---|---|
| `-Dir DIR` | `--dir DIR` | install somewhere else |
| `-Firmware REF` | `--firmware REF` | another firmware than master: a branch, a tag, or a pull request to try as `pull/<number>/head` |
| `-NoUpdate` | `--no-update` | start what is there |
| `-NoStart` | `--no-start` | set up only |

How to fly: [docs/gui.md](docs/gui.md). The rest of this page is for developing: with FlightGear,
the joystick tool, a local Configurator and your own firmware builds.

## Requirements

Windows 10/11 with these on `PATH`:

- `git`
- Python 3.10+ (`python`)
- `make` and `unzip`, e.g. from [MSYS2](https://www.msys2.org/) (`pacman -S make unzip`, add `C:\msys64\usr\bin` to `PATH`)
- Node.js and `pnpm` (for the Configurator)
- Optional: [FlightGear](https://www.flightgear.org/download/) 2024.1 and a USB joystick/gamepad

## Quick start

```powershell
.\setup-sitl.ps1
```

This clones the firmware and configurator into `work/`, installs the MinGW
toolchain and Python packages, builds SITL and launches SITL, the JSBSim bridge
and the Configurator. In the Configurator, choose **Manual** and connect to
`tcp://127.0.0.1:5763`.

Re-run it any time to pull, rebuild and fly. Steps that are already up to date are skipped.

### Flying in the browser

```powershell
.\setup-sitl.ps1 -NoLaunch    # first time
.\fly.ps1                     # once everything is built
```

This opens an RC flying field and puts you beside the runway with the EDF jet. Fly
with a radio or gamepad on USB, or the keyboard; change the aircraft, the wind and
the firmware's settings (Configurator) in the page. A radio on a wireless USB dongle
gets the aircraft's telemetry ([RADIO_LINK.md](RADIO_LINK.md); this needs a firmware with
[pull request 302](https://github.com/WingFlight/wingflight-firmware/pull/302)).
Details: [docs/gui.md](docs/gui.md).

### Everything: SITL + JSBSim + Configurator + joystick + FlightGear

```powershell
.\setup-sitl.ps1 -Joystick -FlightGear -FgfsPath "C:\Program Files\FlightGear 2024.1\bin\fgfs.exe"
```

FlightGear shows the 2 m Edge 540 (downloaded on first use) at the threshold
of KSFO runway 28R, seen from an RC pilot standing 15 m beside it. Arm and
take off. The first FlightGear start can take a few minutes while it loads
scenery.

### Other options

```powershell
.\setup-sitl.ps1 -Joystick                                   # fly with a USB joystick, no FlightGear
.\setup-sitl.ps1 -NoUpdate                                   # rebuild local firmware edits
.\setup-sitl.ps1 -FirmwareBranch sitl -Clean                 # other branch, clean build
.\setup-sitl.ps1 -NoLaunch                                   # prepare and build only
```

FlightGear starts in Tower view (`-FgView 3`): a fixed camera where an RC pilot
stands, 15 m to the right of the take-off point at 1.7 m eye height, following
the aircraft. It zooms in as the aircraft flies away, from 55° up to 25 m to 21°
at 100 m; `X` / `Shift+X` zooms by hand until the next view change, and
`-NoFgZoom` keeps the view at 55°. Move it with `-PilotAlongM` /
`-PilotSideM`; `V` cycles views in-sim.

The launcher reads the runway height from the FlightGear scenery (`fgelev.exe`,
~15 s once per start point, cached in `work/fg-ground-elevation.json`) so
JSBSim's ground matches the rendered one.

To use checkouts you already have, set `WINGFLIGHT_FIRMWARE_DIR` and/or
`WINGFLIGHT_CONFIGURATOR_DIR` (they are used as-is, never pulled).

### Quick launch

Once everything is built, `fly.ps1` starts it in one command:

```powershell
.\fly.ps1                              # the flight simulator in the browser
.\fly.ps1 -Aircraft 3d -Wind light     # jet (default), 3d, stol or 4d
.\fly.ps1 -FlightGear                  # FlightGear instead, with launch.ps1 (add -Gui for both)
.\fly.ps1 -Start air -AltitudeFt 400 -Gui   # any other launch.ps1 option passes through
```

With `-FlightGear`, `-Gui` or an option of `launch.ps1` it starts SITL, the JSBSim
bridge, the Configurator (not with `-NoConfigurator`) and the joystick RC bridge through
`launch.ps1`, trimmed, all stopped again when you exit. It warns up front when no joystick
is plugged in - without an RC source SITL just sits at failsafe. For FlightGear it finds
`fgfs.exe` itself: `-FgfsPath`, else `$env:FGFS_PATH`, else the newest
`C:\Program Files\FlightGear *`. `-FgfsPath`, `-Fg...` options and `-ReplayLog` select
FlightGear by themselves.

Or launch directly with more options (`Get-Help .\sitl\launch.ps1 -Detailed`):

```powershell
.\sitl\launch.ps1 -Trim -Joystick -Configurator -FlightGear `
    -FgfsPath "C:\Program Files\FlightGear 2024.1\bin\fgfs.exe" -StopOnExit
.\sitl\launch.ps1 -FlightGear -FgfsPath "..." -FgView 2      # chase camera behind the aircraft
.\sitl\launch.ps1 -FlightGear -FgfsPath "..." -Wind moderate # fly in wind and gusts
```

### Wind and gusts

Wind is **off** by default. `-Wind` sets a gust level, on `launch.ps1` and on
`setup-sitl.ps1`:

| `-Wind` | Mean wind at 6 m | Gusts |
|---|---|---|
| `off` (default) | none | none |
| `light` | 3 m/s | small |
| `moderate` | 6 m/s | noticeable |
| `strong` | 9 m/s | rough |

The wind blows straight down the start heading, so the take-off is into the
wind, and it is weaker close to the ground. The gusts follow the Dryden
turbulence model and grow with the wind level.

```powershell
.\setup-sitl.ps1 -Joystick -FlightGear -FgfsPath "..." -Wind light
.\sitl\launch.ps1 -Trim -Joystick -FlightGear -FgfsPath "..." -Wind strong
```

### Aircraft

| `-Aircraft` | What it is |
|---|---|
| `wingflight_3d_2m` (default) | 2 m 3D aerobatic plane, 12S, hovers and snaps - [details](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/aircraft-model.md) |
| `wingflight_edf_jet` | 90 mm EDF jet with a 2D thrust-vectoring nozzle, 6S - [details](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/edf-jet-model.md) |
| `wingflight_stol_1m6` | 1.6 m high-wing STOL model with slotted flaps, 6S - [details](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/stol-flaps-model.md) |
| `wingflight_trainer_1m1` | 1.1 m foam high-wing trainer, 3S, fitted to the ESKY trainer's flight logs - [details](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/trainer-model.md) |
| `wingflight_4d_shock` | 1 m 4D shockflyer: bidirectional motor on a pitch/yaw gimbal, 3S - [details](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/shockflyer-4d-model.md). Needs firmware with 4D throttle (`feature/4d`) |

`fly.ps1` sets each of them up by itself. With `launch.ps1`, the jet, the STOL model and
the shockflyer each need two one-off steps, because all three put an actuator on S5/S6 - a vectoring nozzle, a pair of
flaps, a motor gimbal - and none is in the stock mixer:

```powershell
.\sitl\launch.ps1 -Aircraft wingflight_edf_jet -FreshEeprom `
    -Preset models\presets\edf_jet_tvc.txt -Joystick -StopOnExit

.\sitl\launch.ps1 -Aircraft wingflight_stol_1m6 -FreshEeprom `
    -Preset models\presets\stol_flaps.txt -Joystick -StopOnExit

.\sitl\launch.ps1 -Aircraft wingflight_4d_shock -FreshEeprom `
    -Preset models\presets\shockflyer_4d.txt -Joystick -StopOnExit
```

`-FreshEeprom` starts SITL from the firmware defaults (keeping the old file as
`eeprom.bin.bak`). It is needed once, because the servo count is saved config
and SITL only gained outputs S5-S8 in
[firmware#93](https://github.com/WingFlight/wingflight-firmware/pull/93).
`-Preset` pushes the mixer rules, switches and gains in over MSP and restarts
SITL. Both settle into `work\run\eeprom.bin`, so neither is needed again. A
preset can also be applied on its own to a running SITL:

```powershell
work\venv\Scripts\python.exe sitl\apply_preset.py models\presets\edf_jet_tvc.txt
```

Each model is built around something the firmware can already do and had no
airframe to do it with:

- **The jet has no prop wash.** Near zero airspeed its control surfaces do
  nothing at all and the vectored nozzle is the only control it has, which
  makes it a test of the thrust-vector PID loop rather than a refinement on top
  of surfaces that already work.
- **The STOL model has flaps that change everything.** Half flap improves L/D
  from 7.0 to 10.4 and is what gets it off the ground at all - clean, at its
  12.5 deg deck angle, it will not fly. Full flap steepens the glide from 5.2:1
  to 3.7:1 and drops the stall by 19 %, and balloons the aircraft nose-up on
  deployment - the trim change that Wingflight's flap-compensation mixer role
  exists to cancel.
- **The shockflyer turns its thrust round.** The model's ESC brakes the prop,
  turns it and spins it up the other way (0.17 s to a stop from full power),
  and the slipstream over the surfaces goes with it. The firmware's 4D
  reverse-flight logic has to fly it through the stop, and the model measures
  when thrust and airspeed really change sign against when the firmware
  estimates they do.

### Flight physics

The 3D model snaps, spins and drops a wing in the stall. It torque-rolls and
swings left on take-off (it needs right rudder), and its tail wheel steers
with the rudder. The bridge adds a 12S pack that runs down over the flight
(`-BatteryMah 5000`, `-NoBattery`) and gyro/accelerometer noise that grows
with motor RPM (`-ImuNoise 1`, `0` = perfect sensors). Details and measured
numbers: [3D aircraft model](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/aircraft-model.md),
[EDF jet model](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/edf-jet-model.md), [STOL model](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/stol-flaps-model.md),
[4D shockflyer](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/shockflyer-4d-model.md).

### Barometer and ESC telemetry

The FC also gets a barometer and ESC telemetry. The barometer reads JSBSim's
absolute pressure, with noise, drift and an airspeed-dependent static-port error
(`-BaroNoise 1`, `-NoBaro`). The ESC is a FrSky ESC on the FBUS wire, which the
firmware's FBUS master polls for pack voltage under load, current, RPM, mAh and
temperature (`-NoFbusEsc`). The FC's battery meter reads from that ESC. The bridge
also feeds a GPS (position, altitude and ground speed over MSP on TCP 5762,
`-NoGps`). A fresh
`eeprom.bin` has all of this configured; for an existing one, apply
`models\presets\sitl_sensors.txt` once (`-Preset`). Both need the firmware
changes described in [docs/sensors.md](docs/sensors.md).

### Blackbox

SITL has 128 MiB of onboard dataflash, a file at `work\run\blackbox_flash.bin`,
and logs blackbox to it whenever the FC is armed, like an FC with a flash chip.
Download or erase it in the Configurator's Blackbox tab, or copy the logs out
without one:

```powershell
work\venv\Scripts\python.exe sitl\extract_blackbox.py   # -> work\logs\blackbox\sitl_<start time>_NN.bbl
```

An older `eeprom.bin` logs to `SERIAL`; `set blackbox_device = SPIFLASH` (or the
`sitl_sensors.txt` preset) switches it. Details: [docs/blackbox.md](docs/blackbox.md).

### Replaying blackbox logs

Any blackbox log, from a real aircraft or from SITL, can be replayed through the
model. Its servo and motor outputs drive JSBSim open loop, and the model's rates
and attitude come out next to the logged ones, as a CSV and per-axis figures:

```powershell
work\venv\Scripts\python.exe sitl\replay_blackbox.py bbl_logs\YAC55_all_20260923_135842.bbl --log 9 --resync 1
.\sitl\launch.ps1 -ReplayLog LOG.bbl -ReplayArgs "--log", "9" -FlightGear -FgfsPath "..." -StopOnExit   # watch it
```

The replay reads the airframe's servo wiring from the log. The logs are decoded
by `sitl\blackbox_log.py`, so no external decoder is needed. Details:
[docs/blackbox-replay.md](docs/blackbox-replay.md).

## Tests

End-to-end checks over MSP (RC -> mixer -> JSBSim -> fake IMU):

```powershell
.\tests\sitl-rc-check.ps1 -Mode jsbsim   -AutoStartSitl -StopSitlOnExit
.\tests\sitl-rc-check.ps1 -Mode throttle -AutoStartSitl -StopSitlOnExit
.\tests\sitl-rc-check.ps1 -Mode gps      -AutoStartSitl -StopSitlOnExit -FreshEeprom
.\tests\sitl-rc-check.ps1 -Mode baro     -AutoStartSitl -StopSitlOnExit -FreshEeprom
.\tests\sitl-rc-check.ps1 -Mode esc      -AutoStartSitl -StopSitlOnExit -FreshEeprom
.\tests\sitl-rc-check.ps1 -Mode blackbox -AutoStartSitl -StopSitlOnExit -FreshEeprom
```

Other modes: `smoke`, `sweep`, `stress`.

Offline flight-physics checks (JSBSim only, about a minute per model):

```powershell
work\venv\Scripts\python.exe tests\physics_validation.py
work\venv\Scripts\python.exe tests\physics_validation.py --aircraft wingflight_edf_jet
```

Each model runs the checks that mean something for it: the 3D plane gets
snap/spin/hover, the jet gets thrust-vectoring authority and fan spool, the
STOL model gets flap polars, stall speeds and short-field take-off, the 4D
shockflyer gets reversal timing against the firmware's estimates, the gimbal
and tail-first flight. The trainer is held to the response and thrust measured
in its flight logs.

Closed-loop 4D check: firmware with bidirectional throttle (PR #320) in SITL flies the shockflyer
from a ground take-off through a full reversal, tail-first flight and back
(about a minute, needs that SITL build):

```powershell
work\venv\Scripts\python.exe tests\sitl_4d_flight.py
```

Flight simulator in the browser, end to end with a real SITL (jet with vectored nozzle, crash
and reset, aircraft change, Configurator, telemetry to a radio; about four minutes), then its parts
without one (seconds):

```powershell
work\venv\Scripts\python.exe tests\fly_check.py
work\venv\Scripts\python.exe tests\test_fly.py
work\venv\Scripts\python.exe tests\test_radio_link.py
work\venv\Scripts\python.exe tests\test_web_configurator.py
work\venv\Scripts\python.exe tests\gui_check.py          # the page as the bridge's viewer
```

FBUS ESC wire format (8-, 16- and 24-channel master frames; under a second):

```powershell
work\venv\Scripts\python.exe tests\fbus_esc_check.py
```

Blackbox replay and decoder (about a minute):

```powershell
work\venv\Scripts\python.exe tests\replay_check.py
```

## Layout

| Path | Contents |
|---|---|
| `quickstart.ps1`, `.cmd`, `.sh` | One-command setup of the flight simulator in the browser |
| `setup-sitl.ps1` | Checkout, prepare, build and launch |
| `fly.ps1` | Quick launch: the flight simulator, or everything with FlightGear |
| `RADIO_LINK.md` | Interface between a simulator and a radio's USB dongle: sticks in, telemetry out |
| `gui/` | Flight simulator: the web page |
| `sitl/` | Flight simulator (`fly.py`), launcher, JSBSim bridge, GUI server, radio link, FlightGear auto-zoom, joystick RC, preset pusher, blackbox extractor, decoder and replay, Python requirements |
| `models/` | Submodule: the public [wingflight-sim-models](https://github.com/WingFlight/wingflight-sim-models) repo - JSBSim flight models and their docs, FlightGear visuals, FC presets. `setup-sitl.ps1` fetches it; after a plain `git clone` run `git submodule update --init` |
| `tests/` | Automated SITL checks |
| `docs/` | Design notes and guides |
| `work/` | Generated, gitignored: checkouts, venv, logs, `eeprom.bin`, `blackbox_flash.bin` |

## Ports

| Link | Address |
|---|---|
| SITL -> bridge (servo/motor outputs) | `udp://127.0.0.1:9002` |
| Bridge -> SITL (IMU, attitude, position, barometer) | `udp://127.0.0.1:9003` |
| JSBSim -> FlightGear | `udp://127.0.0.1:5550` |
| Flight simulator (browser) | `http://127.0.0.1:5770`, its Configurator `5771` |
| MSP: joystick RC / bridge GPS / Configurator | `tcp://127.0.0.1:5761` / `5762` / `5763` |
| FBUS master (UART4) <-> bridge's ESC | `tcp://127.0.0.1:5764` |
| CRSF receiver (UART5) <-> a radio's dongle | `tcp://127.0.0.1:5765` |

Each MSP port serves one client at a time.

## Troubleshooting

- **Bridge shows `packets_rx=0`:** a leftover process still holds the UDP port (`Get-NetUDPEndpoint -LocalPort 9002`).
- **SITL exits after "Save and reboot":** expected, SITL doesn't restart itself. `fly.ps1` starts it again; with `launch.ps1`, launch again.
- **Settings look stale:** `.\fly.ps1 -Fresh`; with `launch.ps1`, delete `work\run\eeprom.bin` to get the firmware defaults back.
- **No barometer, or no battery voltage:** an `eeprom.bin` from an older build has `baro_hardware = NONE` and no FBUS master port. Apply `models\presets\sitl_sensors.txt` (`-Preset`) or use `-FreshEeprom`. The bridge prints `FBUS ESC: cannot connect` when the port is missing.

## More

- [Flight simulator in the browser](docs/gui.md)
- [Radio link: a dongle's sticks and telemetry](RADIO_LINK.md)
- [3D aircraft model](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/aircraft-model.md)
- [EDF jet model and thrust vectoring](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/edf-jet-model.md)
- [STOL model and flaps](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/stol-flaps-model.md)
- [4D shockflyer and reverse flight](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/shockflyer-4d-model.md)
- [Trainer identified from flight logs](https://github.com/WingFlight/wingflight-sim-models/blob/main/docs/trainer-model.md)
- [Barometer and FBUS ESC telemetry](docs/sensors.md)
- [Blackbox logging](docs/blackbox.md)
- [Flight physics from blackbox logs](docs/blackbox-physics.md)
- [Joystick RC input](docs/joystick-rc.md)
- [Configurator connection](docs/configurator-connection.md)
- [JSBSim/FlightGear design notes and pinned versions](docs/jsbsim-flightgear-plan.md)

## License

[GPL-3.0](LICENSE), as the firmware. The browser simulator and the radio link are adapted from
[rotorflight-sim](https://github.com/rotorflight/rotorflight-sim) (GPL-3.0).
[three.js](gui/vendor/three/LICENSE) is under the MIT license; the pictures of the flying field are
[public domain](gui/assets/README.md).
