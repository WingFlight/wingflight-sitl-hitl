# Flight physics from blackbox logs

In September 2026 we compared the real flight logs in `bbl_logs/` against the
generic 2 m model (`wingflight_3d_2m`) and against a SITL flight of it. This page
covers what the logs could tell us, what changed as a result, and what they
can't tell us yet.

## The logs

| File | Aircraft | Content |
|---|---|---|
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

**Decoding:** `blackbox_decode` from betaflight's blackbox-tools, or the Python
`orangebox` package, reads these logs. `orangebox` 0.5.0 doesn't `pip install`
(its entry-point metadata is invalid). Its sources work as they are if you add
two things: skip the rolling-erase fragment in front of the first
`H Product:` header, and stop cleanly at a truncated last frame.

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

## What the logs can't give yet

- **Aerodynamic coefficients** (Clδa, Clp, Cmq, …): control power and damping
  scale with dynamic pressure, and nothing in the logs measures airspeed.
  Baro vario in vertical lines is the only speed reference; that was enough
  to spot the spins, but not to identify coefficients.
- **Real-aircraft roll dynamics vs SITL:** the SITL log's ailerons were dead
  (see 1).
- **Absolute thrust, drag, weight:** the YAK's mass, span and prop aren't known.

## For the next logs

1. Log the accelerometer (`blackbox` field `acc`), and GPS if the aircraft has
   one. An airspeed sensor would turn all of the above into coefficients.
2. At steady cruise and in a hover, fly doublets on each axis: stick one way,
   then the other, then back to centre, about 0.3 s each.
3. Write down the aircraft's weight, span and throws (degrees at full servo
   travel).
4. For a SITL comparison, fly the same manoeuvres with the same config in
   SITL. With the YAK's config that means `-AileronServos same`.
