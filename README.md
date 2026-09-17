# Wingflight SITL / HITL

Simulation tooling for [Wingflight](https://github.com/WingFlight/wingflight-firmware):
fly the real firmware against [JSBSim](https://jsbsim.sourceforge.net/) physics,
optionally rendered in [FlightGear](https://www.flightgear.org/), and configure
it from the Wingflight Configurator.

SITL (Software In The Loop) runs today. HITL (a real flight controller in the
loop), more aircraft models and automated test runs will be added here.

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
the aircraft at a fixed 55° field of view. Move it with `-PilotAlongM` /
`-PilotSideM`; `V` cycles views in-sim.

The launcher reads the runway height from the FlightGear scenery (`fgelev.exe`,
~15 s once per start point, cached in `work/fg-ground-elevation.json`) so
JSBSim's ground matches the rendered one.

To use checkouts you already have, set `WINGFLIGHT_FIRMWARE_DIR` and/or
`WINGFLIGHT_CONFIGURATOR_DIR` (they are used as-is, never pulled).

### Quick launch

Once everything is built, `fly.ps1` is the whole setup in one command - SITL,
the JSBSim bridge, FlightGear, the Configurator and the joystick RC bridge,
trimmed, in moderate wind, all stopped again when you exit:

```powershell
.\fly.ps1
.\fly.ps1 -Wind off -FgView 2          # calm air, chase camera
.\fly.ps1 -NoConfigurator              # skip the Configurator window
.\fly.ps1 -Start air -AltitudeFt 400   # any other launch.ps1 option passes through
```

It finds `fgfs.exe` itself (newest `C:\Program Files\FlightGear *`, else
`$env:FGFS_PATH`, else `-FgfsPath`) and warns up front when no joystick is
plugged in - without an RC source SITL just sits at failsafe.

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

### Flight physics

The 3D model snaps, spins and drops a wing in the stall. It torque-rolls and
swings left on take-off (it needs right rudder), and its tail wheel steers
with the rudder. The bridge adds a 12S pack that runs down over the flight
(`-BatteryMah 5000`, `-NoBattery`) and gyro/accelerometer noise that grows
with motor RPM (`-ImuNoise 1`, `0` = perfect sensors). Details and measured
numbers: [3D aircraft model](docs/aircraft-model.md).

## Tests

End-to-end checks over MSP (RC -> mixer -> JSBSim -> fake IMU):

```powershell
.\tests\sitl-rc-check.ps1 -Mode jsbsim   -AutoStartSitl -StopSitlOnExit
.\tests\sitl-rc-check.ps1 -Mode throttle -AutoStartSitl -StopSitlOnExit
.\tests\sitl-rc-check.ps1 -Mode gps      -AutoStartSitl -StopSitlOnExit -FreshEeprom
```

Other modes: `smoke`, `sweep`, `stress`.

Offline flight-physics checks (JSBSim only, about a minute):

```powershell
work\venv\Scripts\python.exe tests\physics_validation.py
```

## Layout

| Path | Contents |
|---|---|
| `setup-sitl.ps1` | Checkout, prepare, build and launch |
| `fly.ps1` | Quick launch: the full flying setup in one command |
| `sitl/` | Launcher, JSBSim bridge, joystick RC, Python requirements |
| `models/` | JSBSim flight models and FlightGear visuals |
| `tests/` | Automated SITL checks |
| `docs/` | Design notes and guides |
| `work/` | Generated, gitignored: checkouts, venv, logs, `eeprom.bin` |

## Ports

| Link | Address |
|---|---|
| SITL -> bridge (servo/motor outputs) | `udp://127.0.0.1:9002` |
| Bridge -> SITL (IMU, attitude, position) | `udp://127.0.0.1:9003` |
| JSBSim -> FlightGear | `udp://127.0.0.1:5550` |
| MSP: joystick RC / bridge GPS / Configurator | `tcp://127.0.0.1:5761` / `5762` / `5763` |

Each MSP port serves one client at a time.

## Troubleshooting

- **Bridge shows `packets_rx=0`:** a leftover process still holds the UDP port (`Get-NetUDPEndpoint -LocalPort 9002`).
- **SITL exits after "Save and reboot":** expected, SITL doesn't restart itself. Launch again.
- **Settings look stale:** delete `work\run\eeprom.bin` to get the firmware defaults back.

## More

- [Joystick RC input](docs/joystick-rc.md)
- [Configurator connection](docs/configurator-connection.md)
- [3D aircraft model](docs/aircraft-model.md)
- [JSBSim/FlightGear design notes and pinned versions](docs/jsbsim-flightgear-plan.md)
