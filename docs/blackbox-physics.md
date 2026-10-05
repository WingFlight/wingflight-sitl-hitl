# Flight physics from blackbox logs

In September 2026 we compared the real flight logs in `bbl_logs/` against the
generic 2 m model (`wingflight_3d_2m`) and against a SITL flight of it. This page
covers what the logs could tell us, what changed as a result, and what they
can't tell us yet.

## The logs

| File | Aircraft | Content |
|---|---|---|
| `ESKY_all_20261004_100212.bbl` | ESKY, 3S (12.6 V full), about 24 A peak, GPS fitted | 26 logs; the last 5 (22–26, 73–470 s at 677 Hz) are covered [below](#the-esky-logs-october-2026) |
| `YAC55_all_20260923_135842.bbl` | YAK 55, 6S (25.2 V full), about 29 A peak | 18 logs; 12 are flights (logs 3, 6–10, 12, 14–18), about 4000 s at 1 kHz |
| `YAC55_20260917_193726.bbl`, `WGFL_BLACKBOX_LOG_YAC55_…BBL` | YAK 55 | ground / bench only |
| `Sbach_342_20260811_134528.bbl` | Sbach 342, 4S | 35 s, ground only |
| `wflt_20260923_083324.bbl` | SITL, `wingflight_3d_2m` | 813 s at 1 kHz, including hovers |

Recorded: `rcCommand`, `setpoint`, the PID terms, `mixer`, `servo[0..4]`,
`motor[0]` (0–1000), `gyroRAW`/`gyroADC` (°/s), `attitude` (decidegrees; pitch
is **negative nose-up**), baro `altitude`/`vario` (cm, cm/s), `Vbat`/`Ibat`
(0.01 V / 0.01 A) and `motor1speed` (ESC RPM telemetry).

Not recorded: accelerometer, GPS and airspeed. No motor pole count is logged
either, so `motor1speed` is only used as a ratio to its maximum.

YAK 55 channel mapping: `servo[0]` and `servo[1]` are the ailerons, both
carrying the *same* signal (44 µs apart, correlation 0.99999), `servo[2]` is
the elevator and `servo[3]` the rudder (limits 1140–1860 µs). The mixer order
is roll / pitch / yaw.

**Decoding:** `sitl/blackbox_log.py` reads these logs, with nothing else to
install ([blackbox-replay.md](blackbox-replay.md#decoding)). `blackbox_decode`
from betaflight's blackbox-tools works too. The Python `orangebox` package
0.5.0 doesn't `pip install`: its entry-point metadata is invalid.

## What the logs showed

### 1. The SITL flight had no ailerons (a bridge / config mismatch)

The logged `servo[]` value is the final output, after servo reversal
(`getServoOutput()`). The SITL session ran a config with the YAK's servo setup,
where S1 and S2 carry the same signal. The bridge flies `(S1 − S2) / 2`, which
in that case is a constant −0.044. In the logged SITL hovers the FC pinned both
servos at 975 µs, and the model still torque-rolled at about −100 °/s. The real
YAK holds a hover at a median of −15 °/s with about 100 µs of aileron.

**Change:** the bridge has `--aileron-servos opposite|same` (launcher
`-AileronServos`). It also warns when S1 and S2 move against the setting,
which on the logged SITL stream fires after 2.3 s. Because of this, any
roll-axis comparison against that SITL log is meaningless. The pitch and yaw
comparisons below are unaffected.

### 2. Spins: the model rolled too much and went flat with power

The real flights contain 13 sustained spins (|yaw| > 120 °/s, sinking, over 1 s).
Every one has full rudder and mostly about 80 % up elevator. The roll-to-yaw
ratio and the nose attitude are dimensionless, so they carry over to a
different-size aircraft:

| Case | Real YAK 55 | Model before | Model now |
|---|---|---|---|
| Idle, ailerons neutral | not logged (every neutral-aileron spin had power on) | roll/yaw 2.54, α 24°, nose 57° down | **1.28**, α 37°, nose 51° down |
| Power on, ailerons neutral | roll/yaw **1.15–1.36**, nose 46–56° down, sink 7.5–12 m/s | flat spin: 446 °/s yaw, α 96°, nose level | **1.09**, α 37°, nose 47° down |
| Pro-spin aileron (60–150 µs) | roll/yaw 1.9–3.0 (median 2.2), nose 42–57° down | idle: spiral, roll/yaw 4.5 | idle: spiral, roll/yaw 4.3; with power 1.1 |

A steady spin about a vertical axis with the nose 50° down has body
roll/yaw = tan 50° ≈ 1.2, which is what the real YAK shows. The model
had two physics gaps:

- **Autorotation driven by body roll only.** What tilts the two wings'
  angle of attack apart is rotation about the velocity vector,
  `p cos α + r sin α`. The model now drives `Cl_autorotation` and `Cl_p` with
  `p + r·g(α)`, where `g` ≈ tan α through the stall, fading to 0 at 90° and in
  tail-first flow. Using `p cos α + r sin α` directly would turn roll damping
  into roll drive at α 180°, which is a hover.
- **Slipstream fixed on the tail.** 60 % of the tail always saw the prop jet,
  so full up elevator stayed fully effective at α 90° and held any power-on
  spin flat. The share now falls off with the jet's drift over the tail arm,
  `l × crossflow / u_wash`, where the crossflow includes the tail's own motion
  from yaw and pitch rate. It is at half coverage at 0.3 m drift.

Everything else in `tests/physics_validation.py` stays within a few percent:
static thrust, trim, roll rates, snap, stall, hover, take-off, taxi, endurance
and wind. The new `spin-power` check covers the power-on spin. See
[aircraft-model.md](aircraft-model.md#validation-jsbsim-run-offline-no-sitl).

### 3. Pitch and yaw response: SITL is close to the real aircraft

This compares frequency responses from servo µs to body rate
(cross-spectral H1, 200 Hz, 1.28 s windows), real YAK vs the SITL flight.

| Axis / condition | Real, gain at 0.8 / 1.6 / 3.1 Hz (°/s per µs) | SITL |
|---|---|---|
| Pitch, cruise | 0.89 / 0.87 / 0.68, phase −38 / −54 / −127° | 1.09 / 1.05 / 0.90, −34 / −59 / −116° |
| Pitch, hover | 0.41 / 0.36 / 0.17 | 0.28 / 0.28 / 0.18 |
| Yaw, hover | 0.20 / 0.18 / 0.11 | 0.24 / 0.25 / 0.12 |
| Yaw, cruise | 0.17 / 0.19 / 0.24 | 0.09 / 0.38 / 0.44 (sign flipped: the servo directions differ) |

The two aircraft differ in size and µs-per-degree, so this is a
plausibility check rather than a fit. Still, per µs the SITL plant is within
about 30 % of the real one in pitch and in hover yaw, and its phase lag
(servo + delay + airframe) matches within about 10°. No change was made.

### 4. Hover and power

| | Real YAK 55 | Model |
|---|---|---|
| Hover throttle | 85 % (motor 847/1000), RPM 82 % of max, 16 A of 29 A peak | 62 % |
| Implied static thrust / weight | ≈ 1 / 0.82² ≈ 1.5 | 2.5 (16.1 kg / 6.5 kg) |
| Power scaling | current ∝ RPM³ (level 45 % RPM → 2.7 A, hover 82 % → 16 A) | JSBSim propeller, same law |
| Aileron to hold torque roll in a hover | about 100 µs (20 % of 500 µs) | about 15 % of throw (torque 2.7 N·m, full-aileron hover moment 18 N·m) |

Thrust/weight is specific to each airframe (the YAK is a small 6S model), so the
2 m model keeps its 2.5. The torque-roll trim agrees.

### 5. Gyro vibration

Real `gyroRAW` above 40 Hz (1σ, roll / pitch / yaw) grows from 0.4 °/s at idle
to 9 / 23 / 10 °/s at full RPM, with its main peak near 180 Hz. After the FC's
filters (`gyroADC`) it is 0.4–1.0 °/s at every RPM. The bridge's
`--imu-noise 1` is broadband, because SITL samples it once per 120 Hz packet
and a real prop tone would alias. It puts about 2 °/s in front of those
filters, which ends up in the same range as the real filtered gyro. No change
was made; this is setup-specific (balance, mounting) anyway.

## The ESKY logs (October 2026)

Logs 22–26 of `ESKY_all_20261004_100212.bbl` are five flights of a 3S
aerobatic plane (firmware 4.6.0 to 0.0.30, `FRSK VANTAC_RF007`): 217, 470, 73,
321 and 74 s. They have rolls, vertical lines and knife-edge passes, but no
spins or steady prop hangs.

### GPS was on, but none of it is in the logs

The aircraft has GPS: `features` has FEATURE_GPS (bit 7) set, which the earlier
ESKY logs 1–13 don't, and the header carries the `gps_nav` settings. But no log
has a `Field G name` header, so there are no G (position/speed) or H (home)
frames. `fields_mask` is `519807` (`0x7EE7F`): bit 12 (`blackbox_log_gps`)
and bit 7 (`blackbox_log_acc`) are off. That is the firmware's default field
set (`src/main/pg/blackbox.c`). It logs GPS only when someone turns it on:
Configurator, *Blackbox → GPS*, or `models\presets\physics_logging.txt`.

GPS doesn't reach the logs any other way either. The slow frame's `stateFlags`
is the arming state, not the fix. `altitude`/`vario` is the FC's fused
estimate: a baro when there is one, GPS altitude without one
(`flight/position.c`). It zeroes at arming and ends within 1–2 m of it, which
looks like a baro. It is not GPS speed either way.

Logs 23–26 also give a start date in July 2026, although their firmware was
built on 1 October, so the RTC got a wrong date.

### Replay through the 2 m model

`replay_blackbox.py --resync 1` detects `same` aileron servos plus
`--invert-aileron --invert-elevator`:

| Log | Roll corr / gain | Pitch corr / gain | Yaw corr / gain | Windows held |
|---|---|---|---|---|
| 22 | 0.50 / 1.77 | 0.57 / 1.81 | 0.22 / 0.66 | 57 of 218 |
| 23 | 0.47 / 1.66 | 0.59 / 1.56 | 0.15 / 0.48 | 139 of 470 |
| 24 | 0.43 / 0.94 | 0.47 / 1.13 | 0.21 / 0.25 | 37 of 74 |
| 25 | 0.67 / 1.57 | 0.65 / 1.66 | 0.34 / 0.55 | 72 of 321 |
| 26 | 0.52 / 1.41 | 0.42 / 0.96 | 0.23 / 0.31 | 23 of 74 |

Gains above 1 in roll and pitch mean a 2 m model with the ESKY's servo travel
(about ±700 µs, against the model's ±500 µs) is the stronger airframe. Nothing
can be tuned from that. Yaw correlates poorly in every flight. With the yaw
loop closed, the real ESKY shows almost no yaw in aileron rolls (median
r/p 0.00). Fed the same rudder, the model yaws (r/p +0.06), so the rudder the
FC needed for the ESKY's adverse yaw is more than the model needs.

A least-squares fit of ṗ and ṙ to p, r, aileron and rudder, on the log and on
the model with the same inputs, only reaches R² 0.1–0.25 on the real aircraft.
Control power goes with airspeed squared, and with no speed in the log,
stretches flown at different speeds mix. With GPS speed this fit is
the next step.

### Knife-edge: airframe-specific, no change

Knife-edge passes (|bank| 90 ± 15°, pitch within 15°, over 0.8 s) give the
aileron needed to hold the bank against roll from rudder and sideslip. As a
fraction of each axis's 99.5th-percentile command, signed positive into the
bank:

| | Rudder | Aileron |
|---|---|---|
| ESKY, near full rudder (logs 22, 23) | 0.62–1.00 | +0.11 to +0.38 |
| ESKY, little rudder (logs 23, 25, 26) | 0.08–0.17 | +0.04 to +0.12 |
| YAK 55 (logs 3, 6, 9, 10, 12, 18) | −0.09 to +1.00 | −0.10 to +0.08 (−0.02 at full rudder) |
| Model, tunnel at 15 m/s, full rudder, yaw balanced (β ≈ 40°) | 1.00 | +0.02 to +0.03 |

The ESKY rolls back toward upright under rudder and needs up to a third of
its aileron to stop it. The YAK hardly couples at all, and the model sits with
the YAK. This depends on wing position, dihedral and fin height, so the
generic model was left alone.

### Vertical lines: the one speed reference

Climbing at 65–80° pitch, `vario` is close to airspeed. The ESKY goes up at
about 10–13 m/s with 80–95 % throttle. It holds the roll axis with
+30 to +50 of roll command against prop torque (6–10 %), and rolls at up to
160 °/s in vertical rolls (log 25). Upright and level at 65 % throttle, the
torque trim is under 2 %. Both agree with the model's torque-roll
trim in [Hover and power](#4-hover-and-power).

### What changed

No change to the model's aerodynamics: nothing in these five flights points
at a gap that would hold across airframes. What changed is that the next
flights with GPS will be usable:

- `sitl/blackbox_log.py` decodes G and H frames (`log.gps`, `log.gps_at()`)
  instead of only skipping them.
- `sitl/replay_blackbox.py` air-starts and re-seeds at the logged GPS speed
  when a log has one, and writes it to the CSV (`log_gps_speed_mps`).
- `sitl\launch.ps1` feeds GPS to SITL by default (`-NoGps` to opt out), so
  SITL logs carry GPS like the aircraft's would.
- `models\presets\sitl_sensors.txt` and the new
  `models\presets\physics_logging.txt` turn on `blackbox_log_gps` and
  `blackbox_log_acc`.
- The `blackbox` SITL check turns both fields on and requires G frames in its
  log. First result (2026-10-04): 45 GPS frames in 10.6 s at the 5 Hz feed,
  ground speed 43.6–56 m/s against JSBSim's.

### The first log with GPS (5 October)

`ESKY_all_20261005_163344.bbl` repeats logs 1–26 and adds log 27: 188 s, with
`blackbox_log_gps` and `blackbox_log_acc` on (`fields_mask` `524287`). Its
start date is July 2026 again.

- **GPS quality:** 1870 fixes at about 10 Hz (median 93 ms, one 1.8 s gap),
  14–19 satellites. The logged speed agrees with speed computed from the
  positions (median 15.9 vs 16.2 m/s, correlation 0.92). The flight covers
  about 290 × 185 m at 13–25 m/s, 32 m/s at most.
- **Wind:** fitting the constant-airspeed circle to level flight
  (|bank| < 35°, |pitch| < 15°) gives 4.7 m/s from 212°. The two halves of the
  flight give 5.0 and 3.9 m/s, and the wind halves the airspeed scatter
  (1.9 against 3.9 m/s). Level airspeed is about 12.3 m/s + 0.093 × throttle %,
  so 18.8 m/s at 70 %.
- **Replay** (`--resync 1`): seeding at the GPS speed keeps the model on the
  logged attitude for a whole window in 88 of 188 windows, against 39 with the
  default `--airspeed-kts`. Correcting the GPS speed for the wind gives 83, no
  better, so the replay uses ground speed.
- **Aileron and prop wash:** fitting ṗ = δa·(k_V·V² + k_R·RPM²) + … gives the
  slipstream about 38 % of the ESKY's aileron power at 20 m/s and 70 % RPM
  (90 % bootstrap interval 20–50 %). The model's tunnel gives 37 % at 15 m/s
  and 70 % throttle. They agree, so no change. Roll control power goes as
  V^1.98 and roll damping as V^0.91 across speed bins, as theory says.
- **Not usable yet:** the same fit on pitch and yaw only reaches R² 0.03. In
  this wind most surface motion is the FC rejecting gusts, which biases the
  fit. There were 11 half-second stretches of steady rolling and no idle
  glide (only the landing flare), so neither steady roll rate nor the glide
  ratio can be measured.

No model change came out of this log. The next flight needs calmer air and the
manoeuvres in [For the next logs](#for-the-next-logs). The ESKY's weight, span,
wing area and throws would turn these into coefficients.

## What the logs can't give yet

- **Aerodynamic coefficients** (Clδa, Clp, Cmq, …): control power and damping
  scale with dynamic pressure, and nothing in the logs measures airspeed.
  Baro vario in vertical lines is the only speed reference; that was enough
  to spot the spins, but not to identify coefficients.
- **Real-aircraft roll dynamics vs SITL:** the SITL log's ailerons were dead
  (see 1).
- **Absolute thrust, drag, weight:** the YAK's mass, span and prop aren't known.

## For the next logs

1. Log the accelerometer and GPS: apply `models\presets\physics_logging.txt`,
   or tick both under *Blackbox* in the Configurator. Having FEATURE_GPS on is
   not enough (see [the ESKY logs](#gps-was-on-but-none-of-it-is-in-the-logs)).
   Check the first log with `sitl\blackbox_log.py LOG.bbl --index N`; it prints
   the number of GPS frames. An airspeed sensor would turn all of the above
   into coefficients.
2. At steady cruise and in a hover, fly doublets on each axis: stick one way,
   then the other, then back to centre, about 0.3 s each.
3. Write down the aircraft's weight, span and throws (degrees at full servo
   travel).
4. For a SITL comparison, fly the same manoeuvres with the same config in
   SITL. With the YAK's config that means `-AileronServos same`.
