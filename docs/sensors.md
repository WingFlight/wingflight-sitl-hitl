# Barometer and FBUS ESC telemetry

The JSBSim bridge feeds SITL two sensors besides the IMU:

- a **barometer**: JSBSim's static pressure and temperature at the aircraft, with noise, drift and a static-port error;
- a **FrSky ESC on the FBUS wire**: pack voltage under load, motor current, electrical RPM, charge used and ESC temperature, polled by the firmware's FBUS master.

It also feeds a **GPS** over MSP (`MSP_SET_RAW_GPS` on TCP 5762, UART2, 5 Hz): JSBSim's
position, altitude and ground speed, with 10 satellites and a 3D fix. It has no ground
course, because that message carries none.

All three are on by default. The FC's battery meter reads from the ESC, because SITL has no ADC. So battery warnings, the OSD/Configurator voltage and mAh counters, and cell-count detection all follow the simulated pack.

They need a SITL build that has the firmware side, described [below](#firmware-side).

## Quick start

```powershell
.\sitl\launch.ps1 -FreshEeprom -Joystick -StopOnExit          # new eeprom.bin: everything already configured
.\sitl\launch.ps1 -Preset models\presets\sitl_sensors.txt ... # or keep yours and add just these settings
```

In the Configurator, the barometer shows as `FAKE` on the Setup tab. Battery voltage and current appear
once the FBUS master has found the ESC, within its 5 s sensor scan after SITL starts. The ESC's RPM,
temperature and mAh are on the Motors tab.

Bridge options (`launch.ps1` passes the same ones through):

| Bridge | `launch.ps1` | Effect |
|---|---|---|
| `--baro-noise 1` | `-BaroNoise 1` | Baro noise, drift and static-port error as a multiple of the built-in level; 0 = perfect |
| `--no-baro` | `-NoBaro` | Send no baro; SITL falls back to a noise-free pressure from the height above the start point |
| `--no-fbus-esc` | `-NoFbusEsc` | No ESC on the FBUS port |
| `--msp-gps` | on unless `-NoGps` | Feed GPS on SITL's second MSP port (`--msp-gps-port 5762`, `--msp-gps-rate 5`) |
| `--fbus-port 5764` | | SITL TCP port of the UART set to FBUS master |
| `--fbus-esc-phy-id 0x0A` | | FBUS physical ID the ESC answers on (0..26) |

The status line shows both: `esc=48.3V 53161erpm 117mAh 18C fbus=up/1387polls`. `fbus=up` with 0 polls
means the bridge is connected but the master has not found the ESC yet, or is not polling it.

## Barometer

SITL's fake baro is set from a `baro_packet` the bridge sends alongside every `fdm_packet`:

| Field | Unit |
|---|---|
| `timestamp` | s, JSBSim sim time |
| `pressure_pa` | Pa, absolute static pressure |
| `temperature_c` | degC |

Three `double`s, little-endian, 24 bytes, to UDP 9003. SITL tells it apart from the 136-byte
`fdm_packet` by size, so either side can be older than the other. Old firmware drops the
short datagram, and new firmware with an old bridge keeps its position-derived fallback.

The pressure is absolute at the true MSL altitude, over a ground whose height matches FlightGear's
runway. Before this, SITL derived the pressure from the height above the start point, so the
FC always believed it took off at 0 m MSL.

What the sensor gets wrong, on purpose:

| Error | Size | Why it matters |
|---|---|---|
| Noise | 1.5 Pa RMS per sample (~12 cm) | MS5611 / BMP388 class |
| Drift | random walk, ~5 Pa (~40 cm) over 10 min | why the FC re-zeroes on the ground |
| Static-port error | -2 % of dynamic pressure: +0.4 m at 20 m/s, +1.6 m at 40 m/s | a dive or a throttle change reads as a climb, which is what upsets an altitude hold on a fixed-wing aircraft |

### Two things the baro makes visible

- **The FC only trusts baro altitude from -25 m to +150 m around its ground zero**
  (`positionUpdate()` in `flight/position.c`). Outside that band it stops updating
  and the estimate decays. A model that climbs past 150 m above its take-off point loses its
  baro altitude. The same is true in an air start that glides more than 25 m below the point
  where the baro zeroed: `sitl-rc-check.ps1 -Mode baro` measures inside the band for this
  reason.
- **The baro zeroes on its first ~100 samples** after boot, wherever the aircraft is. SITL's
  fake baro reports nothing until the bridge has sent its first sample. Otherwise it would
  zero on a made-up 0 m MSL, and at any real airfield every reading after that would fall
  outside the band above.

## FBUS ESC

FBUS is half-duplex on a single wire. Every master frame is a control frame with the servo
channels, then a 10-byte downlink slot that polls one sensor physical ID. The control frame's
size follows `fbus_master_channels`: 38 bytes (`0x23 0xFF ...`) for 24 channels, the firmware's
default, 27 (`0x18 0xFF ...`) for 16 and 16 (`0x0D 0xFF ...`) for 8. The bridge takes all three.
The polled sensor answers in the gap with a 10-byte data frame:

```
0x08  phyID+check bits  0x10  appId (LE16)  value (LE32)  checksum
```

The ESC takes turns between its three FrSky app IDs, one per poll:

| App ID | Low 16 bits | High 16 bits |
|---|---|---|
| `0x0B50` ESC power | voltage, 0.01 V | current, 0.01 A |
| `0x0B60` RPM/consumption | eRPM / 100 | mAh |
| `0x0B70` temperature | degC (low 8 bits) | |

These are the layouts `fbusSensorProcessData()` in `drivers/fbus_sensor.c` decodes.

**The echo.** On a single wire the master hears its own frame, and `fbus_master.c`
skips as many bytes as it sent after each send for that reason. SITL's serial port is a TCP
socket with no echo, so the bridge echoes every frame back before answering. Without the
echo the master swallows the ESC's reply as if it were its own frame.

**Discovery.** For `sensorDiscoveryTimeMs` (5 s) after boot the master scans IDs 0..26 one
poll at a time, and after that it polls only the IDs that answered. If SITL starts long before
the bridge connects, the scan has already ended. The master then finds nothing, waits and
rescans, so the ESC appears one scan later.

**What the ESC reports.**

- Voltage: the Battery model's open-circuit voltage minus the load sag, 3 mOhm per cell
  (~2 V at 50 A on 12S). The motor already feels that sag through the engine file's
  `<coilresistance>`. This only makes the reading agree with it.
- eRPM: mechanical RPM × poles / 2, with the pole count from the aircraft profile (14 for
  the propeller models, 4 for the EDF's inrunner). The FC divides by `motor_poles` / 2, and
  `motor_poles` defaults to 0 (divisor 1), so set it to see mechanical RPM
  (`set motor_poles = 14`). The wire carries eRPM / 100, so readings come in steps of 100.
- Temperature: one thermal mass, I²R losses in and convection out, with more cooling as
  airspeed rises. Left at full throttle on the ground, the ESC heats up over a minute or two.
  In the air it stays near ambient.
- mAh and temperature reset with the flight after a crash auto-reset, like a fresh pack.

Only aircraft with a Battery model (`cells` in the bridge's aircraft profile) have an ESC. The
piston `c172p` has none.

## Firmware side

The firmware changes are on the firmware checkout's `sitl-baro-fbus-esc` branch, until they land:

- **Baro detection.** `baroDetect()` returned early on a board without a bus, so SITL's fake
  baro was never detected, and the `fakeBaroSet()` calls in `target.c` updated a sensor
  nobody read. It is now detected as `BARO_FAKE` (`baro_hardware = AUTO` or `FAKE`), and
  SITL's default is `AUTO`.
- **`baro_packet`** in `target/SITL/target.h`, dispatched by size in `udpThread()`.
- **Serial RX callbacks on TCP ports.** `tcpDataIn()` now hands bytes to a port's
  `rxCallback`, as a UART IRQ does. Before this, callback-driven protocols such as the FBUS
  master never heard anything in SITL.
- **A thread-safe SITL clock.** Those callbacks run on the TCP thread and timestamp with
  `micros()`. SITL's `micros64()`/`millis64()` updated shared state without a lock, and a
  race threw the FC clock forward by hours, stalling every timed task within seconds of the
  first sensor reply.
- **ESC telemetry compiled in.** `USE_ESC_SENSOR` no longer depends on DShot for
  `SIMULATOR_BUILD`. The BLHeli/AM32 pass-through programming and SRXL2 ESC paths it pulls
  in are compiled out of SITL, because they need hardware SITL doesn't have.
- **Config defaults** (`target/SITL/config.c`): UART4 = FBUS master,
  `esc_sensor_protocol = FBUS`, `battery_meter = ESC`, `current_meter = ESC`.

## Checks

```powershell
.\tests\sitl-rc-check.ps1 -Mode baro -AutoStartSitl -StopSitlOnExit -FreshEeprom
.\tests\sitl-rc-check.ps1 -Mode esc  -AutoStartSitl -StopSitlOnExit -FreshEeprom
```

- `baro`: the fake baro is detected, and over a disarmed glide the FC's altitude
  (`MSP_ALTITUDE`) falls by what JSBSim's does, within 2 m + 30 %.
- `esc`: the ESC is found over FBUS, then armed at 1800 µs. The FC's `MSP_MOTOR_TELEMETRY`
  must show a plausible RPM, current, voltage sag and a rising mAh count, and `MSP_BATTERY_STATE` must
  agree with it.

First results (2026-09-23): baro, FC −9.39 m vs JSBSim −10.03 m over a 2.5 s glide. ESC,
48.34 V (2.06 V sag), 50.9 A, 53161 eRPM, 117 mAh; FC battery 12S 48.34 V 50.94 A.
