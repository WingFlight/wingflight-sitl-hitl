# Replaying blackbox logs through the model

`sitl/replay_blackbox.py` flies the JSBSim model with a blackbox log's servo and
motor outputs and puts the model's response next to what the logged aircraft did.
It is open loop, and nothing else runs: no SITL, no RC. The logged `servo[]` (µs)
and `motor[0]` (0–1000) go through the same actuator mapping, battery and wind code
the bridge uses for SITL's servo packets, so the model gets exactly what it would get
if the FC had flown it in SITL.

It answers: *given what the FC actually commanded, does the model move like the real
aircraft did?* This is a model check, not a re-run of the flight. Nothing steers the
model back toward the logged flight path, so it drifts away within seconds, and
`--resync` (below) is how you get useful numbers out of a whole flight.

## Running it

```powershell
# What's in a file (one log per arming)
work\venv\Scripts\python.exe sitl\replay_blackbox.py bbl_logs\YAC55_all_20260923_135842.bbl --list

# Log 9, whole flight, re-seeded from the log every second
work\venv\Scripts\python.exe sitl\replay_blackbox.py bbl_logs\YAC55_all_20260923_135842.bbl --log 9 --resync 1

# A 20 s stretch from 120 s in, air start at 18 m/s
work\venv\Scripts\python.exe sitl\replay_blackbox.py LOG.bbl --log 9 --from-s 120 --duration-s 20 --airspeed-kts 35
```

To watch it, add FlightGear through the launcher. It sets up FlightGear, the ground
height and the visual as for a SITL flight, and runs the replay in place of SITL and
the bridge:

```powershell
.\sitl\launch.ps1 -ReplayLog bbl_logs\YAC55_all_20260923_135842.bbl -ReplayArgs "--log", "9", "--resync", "2" `
    -FlightGear -FgfsPath "C:\Program Files\FlightGear 2024.1\bin\fgfs.exe" -StopOnExit
```

With FlightGear the replay runs in real time (`--speed 0.5` for half speed). Without
it, it runs as fast as it can: a 7-minute flight takes about 5 s.

## What comes out

A summary per axis. Rates are in JSBSim's body axes (p roll right, q nose up, r nose
right), in deg/s:

```
  axis   log RMS   model RMS   error RMS   corr   gain model/log
  p roll    140.5       170.9       142.2    0.67    0.73
  q pitch    61.9        85.2        59.7    0.70    0.98
  r yaw      50.7        57.5        50.3    0.59    0.65
  428 windows of 1.0 s: attitude stayed within 30 deg of the log for the whole window in 40; ...
```

*gain* is the least-squares factor from logged to model rate. Below 1 means the model
answers the same servo command with a smaller rate than the real aircraft did.

It also writes a CSV to `work\logs\replay\`, one row per 120 Hz step. Each row has the
servo commands, the logged and the model's p/q/r, roll, pitch and heading change,
logged baro height and model height, and the model's airspeed, α, β and surface
commands, plus `log_gps_speed_mps` (`nan` without GPS). Pick another path with
`--csv PATH`, or skip it with `--csv none`.

## How it starts, and `--resync`

- **Ground start** when the log begins at rest (rates, height and throttle all near
  zero for half a second), which is how an armed-on-the-ground log begins. The model
  sits on the FlightGear runway, as in SITL.
- **Air start** otherwise, or with `--init air`. The model takes the log's attitude,
  body rates and baro height. Its prop is spun up to the log's throttle first. The logs
  have no airspeed, so it starts at `--airspeed-kts` (default: the aircraft's cruise
  from its profile) along the body axis.
- **`--resync N`** puts the model back on the log every N seconds: attitude, rates and
  height from the log. It keeps its own airspeed, α and β, since the log has none, and
  keeps its prop RPM. Each stretch between re-seeds is a separate open-loop window with
  its own figures. A window where the model crashes waits for the next re-seed, which
  restarts it at `--airspeed-kts`.
- **With GPS in the log** (`blackbox_log_gps` on, see
  [blackbox-physics.md](blackbox-physics.md#gps-was-on-but-none-of-it-is-in-the-logs)),
  an air start and every re-seed take the logged speed instead: GPS ground speed
  with the baro vario added, held from fix to fix. A re-seed keeps the model's α and
  β and sets its speed to the log's. Below 3 m/s (hover, prop hang, on the
  ground) the speed says nothing about the airflow, and the model keeps its own.
  This is ground speed, so in wind it is off by the wind speed. `--log-wind N E`
  takes a known wind off it (m/s, the direction it blows towards).

Heading is compared as the change since the start, because the model flies from the
FlightGear runway, not from the real field.

## Wiring: detected from the log

A real airframe is rarely wired like Wingflight's default mixer, which the model
assumes (S1 +roll, S2 −roll, S3 +pitch, S4 +yaw). The replay works out the wiring from
the log itself, and prints what it found:

- **`--aileron-servos same`** when S1 and S2 move together (mirrored aileron servos,
  or a Y-lead).
- **`--invert-aileron/-elevator/-rudder`** for each surface whose servo moves against
  the FC's command. The log has both: `mixer[0..2]` is the FC's roll/pitch/yaw command
  before servo reversal, and `servo[]` is the output after it. The model then gets
  the FC's intent, whichever way the real servos were reversed.

A log without `mixer[]` is judged by how the aircraft answered: the stick's effect
on the gyro against its effect on the servo. That holds even if a transmitter channel
was reversed between flights, as the rudder was in one of the December ESKY logs.

A log without `motor[0]` takes its throttle from the servo output that copies the
throttle stick (an FC that drives the ESC from S5, say).

For the YAK 55 logs that is `same` plus `--invert-aileron`. Give any of these options
yourself to switch the detection off, or pass `--no-auto-signs` to keep the default
directions. To reproduce a SITL session rather than a real aircraft, pass the bridge
options that session ran with, e.g. `--aileron-servos opposite --no-auto-signs`.

Every `jsbsim_bridge.py` option that isn't one of the replay's own passes through:
`--aircraft`, `--servo-min/-mid/-max` (the real airframe's servo range, if it isn't
1000–2000 µs), `--wind`, `--battery-mah`, `--fg-port` and the rest.

## Checking the replay itself

```powershell
work\venv\Scripts\python.exe tests\replay_check.py
```

This flies the model for 20 s with random stick motion and records the flight as the
FC would log it: FC gyro signs, pitch negative nose-up, decidegrees, cm, and the mixer
command before servo reversal. It then replays that recording and requires the model to
reproduce it. With 2 s re-seeds, every axis comes back at correlation 1.000 and gain
0.997–1.001, about 1 deg/s RMS, which is the logs' integer rounding. The check runs
twice, with the default wiring and with a mirrored, reversed aileron pair that the
replay has to detect on its own. It also decodes every log in `bbl_logs/` and fails if
any loses sync. It takes about a minute.

The sign conventions come from the firmware's SITL `updateState()` and were checked
against the logs (attitude rate against gyro): φ = `attitude[0]`,
θ = −`attitude[1]`, ψ = `attitude[2]` (decidegrees), p = `gyro[0]`,
q = −`gyro[1]`, r = −`gyro[2]`.

## Decoding

`sitl/blackbox_log.py` is a self-contained decoder in Python and numpy. It needs no
`blackbox_decode` and no `orangebox`. The field layout, predictors, encodings and
frame interval all come from each log's own header, so logs from older firmware decode
too. It skips the erased padding that flashfs leaves after each log, and anything in
front of the first header, such as a rolling-erase fragment. It resyncs at the next
intra frame after a damaged one.

```powershell
work\venv\Scripts\python.exe sitl\blackbox_log.py bbl_logs\YAC55_all_20260923_135842.bbl            # list the logs
work\venv\Scripts\python.exe sitl\blackbox_log.py bbl_logs\YAC55_all_20260923_135842.bbl --index 9 --csv log9.csv
```

Decoding runs at about 50 000 frames/s, so the 131 MB, 18-log YAK file takes 80 s.
Decoded logs are cached in `work\cache\blackbox\`, which brings a second read down to
under a second. All 22 logs in `bbl_logs/` decode with no corrupt frames. 18 end with
the end-of-log marker. The other 4 were cut off mid-frame, with the data simply
stopping, and decode up to that point.

## Limits

- **Open loop.** A 3D aircraft diverges from a replayed command stream within about a
  second. Use `--resync` for statistics, and short windows for looking at one manoeuvre.
- **No airspeed in the logs.** Without GPS, air starts and re-seeds after a crash use
  `--airspeed-kts`. Control power scales with airspeed squared, so a wrong guess shows
  up directly as a wrong *gain*. With GPS the speed comes from the log, as ground
  speed.
- **Different airframe.** Replaying a YAK 55 through the 2 m model compares two
  different aircraft; the deflection per µs is not the same. Treat *gain* as "model
  vs this airframe", not as an error to tune away blindly.
- **Throttle** is `motor[0] / 1000`, the same scale SITL sends the bridge. The model's
  motor, prop and pack are its own, not the logged aircraft's.
