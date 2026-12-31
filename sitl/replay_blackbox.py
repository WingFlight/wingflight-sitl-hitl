#!/usr/bin/env python
"""Replay a blackbox log's servo and motor outputs through the JSBSim model.

Open loop, no SITL: the logged `servo[]` (us) and `motor[0]` (0-1000) drive
the model through the same actuator mapping the bridge uses for SITL's
servo_packet (jsbsim_bridge.apply_actuators, battery, wind), and the model's
response is written next to what the real aircraft did:

  - body rates vs the logged gyro (gyroADC), in JSBSim's p/q/r convention,
  - attitude vs the logged attitude,
  - height vs the logged baro altitude,

as a CSV (work/logs/replay/ by default) plus a per-axis summary. With
--flightgear the replay runs in real time and streams to FlightGear, like the
bridge does.

Nothing closes the loop, so the model drifts away from the logged flight: an
aerobatic model within a few seconds. --resync N re-seeds the model's
attitude, rates and height from the log every N seconds (keeping its own
airspeed), which turns a long flight into a series of short open-loop windows
and gives one error figure per window. The logs carry no airspeed, so an air
start or a resync after a crash takes --airspeed-kts - unless the log has GPS
(blackbox_log_gps on): then every air start and re-seed takes the logged GPS
speed (ground speed and vertical speed combined), which is the airspeed in calm
air, and the CSV gets it next to the model's airspeed.

Sign conventions, from the firmware's SITL updateState() and checked against
the logs: phi = attitude[0], theta = -attitude[1] (the log's pitch is
negative nose-up), psi = attitude[2]; p = gyro[0], q = -gyro[1],
r = -gyro[2]. Heading is compared as the change since the start, because
the model flies from the FlightGear runway, not the real field.

Every jsbsim_bridge.py option that isn't one of the replay's own is passed to
the bridge's setup (--aircraft, --servo-min/mid/max, --invert-*, --wind,
--battery-mah, --fg-port, ...). --aileron-servos is detected from the log
unless given: a real airframe with mirrored aileron servos logs S1 and S2
moving together. Likewise --invert-aileron/-elevator/-rudder: a real
airframe reverses servos to suit its linkages, and the log's mixer[] (the
FC's command) against servo[] shows which, so the model gets the FC's intent.
To reproduce a SITL session instead, pass the bridge options it ran with
(e.g. --aileron-servos opposite --no-auto-signs).

Usage:
    work/venv/Scripts/python.exe sitl/replay_blackbox.py bbl_logs/YAC55_all_20260923_135842.bbl --log 9
    work/venv/Scripts/python.exe sitl/replay_blackbox.py LOG.bbl --log 9 --from-s 120 --duration-s 20 --resync 2
    work/venv/Scripts/python.exe sitl/replay_blackbox.py LOG.bbl --log 9 --flightgear --speed 0.5
    work/venv/Scripts/python.exe sitl/replay_blackbox.py LOG.bbl --list
"""
import argparse
import contextlib
import io
import math
import os
import sys
import time

import numpy as np

import blackbox_log
import jsbsim_bridge as bridge

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CSV_DIR = os.path.join(REPO_ROOT, "work", "logs", "replay")

# The model is "at rest" at the start of a window when all of these hold over
# its first half second: that picks a runway start for a log that begins at
# arming on the ground, and an air start for anything cut from mid-flight.
REST_GYRO_DPS = 15.0
REST_ALT_M = 1.5
REST_THROTTLE = 0.15

# One rate error figure per window, and a window "holds" while the attitude
# is within this of the log's.
DIVERGED_ATTITUDE_DEG = 30.0


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def detect_throttle_servo(log):
    """(servo index, us at zero throttle, us at full) for a log without
    motor[0], from an FC that drives the ESC from a servo output: the servo
    that is a straight copy of the throttle stick rcCommand[4] (0..1000).
    None if there isn't one."""
    if "rcCommand[4]" not in log:
        return None
    stick = log["rcCommand[4]"].astype(float)
    if np.std(stick) < 10.0:
        return None
    for i in range(8):
        name = f"servo[{i}]"
        if name not in log:
            continue
        us = log[name].astype(float)
        if np.std(us) > 0 and np.corrcoef(us, stick)[0, 1] > 0.98:
            # The ends as logged, where the stick got there: a throttle curve or
            # endpoint in the FC needn't be the straight line in between.
            slope, zero = np.polyfit(stick, us, 1)
            low, high = us[stick <= 5], us[stick >= 995]
            return (i, float(np.median(low)) if len(low) else float(zero),
                    float(np.median(high)) if len(high) else float(zero + 1000.0 * slope))
    return None


class LogTrack:
    """The logged signals the replay needs, resampled onto the replay's time
    base, in JSBSim's conventions (degrees, deg/s, metres). wind_ne is the wind
    velocity (north, east, m/s) to take off the GPS velocity."""

    def __init__(self, log, t_from, t_to, dt, wind_ne=None):
        t = log.time_s
        self.t = np.arange(t_from, t_to, dt)
        n = len(self.t)

        def interp(name, default=0.0, scale=1.0):
            if name not in log:
                return np.full(n, default)
            return np.interp(self.t, t, log[name].astype(float)) * scale

        def interp_angle(name, scale):
            # Unwrapped before interpolating, so 359.9 -> 0.1 deg doesn't
            # sweep back through 180 between two samples.
            if name not in log:
                return np.zeros(n)
            a = np.degrees(np.unwrap(np.radians(log[name].astype(float) * scale)))
            return np.interp(self.t, t, a)

        # Servos the log doesn't have stay at 0 us, which the bridge treats as
        # an unpopulated channel: surface neutral, flap up.
        self.servo = np.zeros((n, 8))
        self.servo_logged = []
        for i in range(8):
            name = f"servo[{i}]"
            if name in log:
                self.servo[:, i] = interp(name)
                self.servo_logged.append(i)
        self.has_motor = "motor[0]" in log
        self.throttle = np.clip(interp("motor[0]") / 1000.0, 0.0, 1.0)
        self.throttle_servo = None if self.has_motor else detect_throttle_servo(log)
        if self.throttle_servo:
            index, zero_us, full_us = self.throttle_servo
            self.throttle = np.clip((self.servo[:, index] - zero_us) / (full_us - zero_us), 0.0, 1.0)
            self.servo[:, index] = 0.0      # an ESC, not a flap or a nozzle
            self.servo_logged.remove(index)

        gyro = "gyroADC" if "gyroADC[0]" in log else "gyroRAW"
        self.p = interp(f"{gyro}[0]")
        self.q = -interp(f"{gyro}[1]")
        self.r = -interp(f"{gyro}[2]")
        self.phi = interp_angle("attitude[0]", 0.1)
        self.theta = -interp("attitude[1]", scale=0.1)
        self.psi = interp_angle("attitude[2]", 0.1)
        self.has_alt = "altitude" in log
        self.alt_m = interp("altitude", scale=0.01)

        # GPS speed, held from fix to fix: horizontal ground speed (cm/s) with
        # the vertical speed added, so a vertical line isn't read as 0 m/s.
        # The baro vario is the vertical part: smoother than differencing the
        # GPS altitude, and logged every frame.
        self.has_gps = log.has_gps and "GPS_speed" in log.gps
        self.gps_speed_mps = np.full(n, np.nan)
        if self.has_gps:
            t_us = log.time_us[0] + np.round(self.t * 1e6).astype(np.int64)
            ground = log.gps_at("GPS_speed", t_us) * 0.01
            if wind_ne is not None and "GPS_ground_course" in log.gps:
                course = np.radians(log.gps_at("GPS_ground_course", t_us) * 0.1)
                ground = np.hypot(ground * np.cos(course) - wind_ne[0], ground * np.sin(course) - wind_ne[1])
            vertical = interp("vario", scale=0.01)
            self.gps_speed_mps = np.hypot(ground, vertical)
            self.gps_speed_mps[t_us < log.gps_time_us[0]] = np.nan  # before the first fix

    def __len__(self):
        return len(self.t)

    def at_rest(self, k0, dt):
        sl = slice(k0, k0 + max(1, int(0.5 / dt)))
        return (np.max(np.abs(self.p[sl])) < REST_GYRO_DPS and np.max(np.abs(self.q[sl])) < REST_GYRO_DPS
                and np.max(np.abs(self.r[sl])) < REST_GYRO_DPS and np.max(np.abs(self.alt_m[sl])) < REST_ALT_M
                and np.max(self.throttle[sl]) < REST_THROTTLE)


def detect_aileron_servos(log):
    """'same' when S1 and S2 carry one signal (mirrored servos, a Y-lead),
    'opposite' for Wingflight's default mixer, None if they barely move."""
    if "servo[0]" not in log or "servo[1]" not in log:
        return None
    d1 = np.diff(log["servo[0]"].astype(float))
    d2 = np.diff(log["servo[1]"].astype(float))
    s11, s22 = float(np.dot(d1, d1)), float(np.dot(d2, d2))
    if min(s11, s22) < bridge.AileronWiringCheck.MIN_MOTION_US2:
        return None
    corr = float(np.dot(d1, d2)) / math.sqrt(s11 * s22)
    if corr > 0.9:
        return "same"
    if corr < -0.9:
        return "opposite"
    return None


# The aircraft answers a surface about this much later: the servo, the airframe
# and the gyro filter.
RESPONSE_DELAY_S = 0.12


def surface_direction(log, command, axis):
    """+1 if a rising servo command turns the aircraft the way the model's
    surface does (gyroADC[axis] positive: right wing down, nose down, nose
    left), -1 if the other way, 0 if the log can't tell.

    Servo against gyro alone would show the FC's own feedback, which always
    opposes the rate. So both are taken against the stick, which neither gusts
    nor feedback move: cov(stick, gyro) / cov(stick, servo) is the airframe's
    response. The stick's own direction cancels out, so a transmitter channel
    reversed between two flights doesn't matter."""
    if f"rcCommand[{axis}]" not in log or f"gyroADC[{axis}]" not in log:
        return 0
    stick = log[f"rcCommand[{axis}]"].astype(float)
    gyro = log[f"gyroADC[{axis}]"].astype(float)
    n = int(round(RESPONSE_DELAY_S / float(np.median(np.diff(log.time_s)))))
    stick, command, gyro = stick[:-n or None], command[:-n or None], gyro[n:]
    if min(np.std(stick), np.std(command), np.std(gyro)) == 0:
        return 0
    to_servo = float(np.corrcoef(stick, command)[0, 1])
    to_gyro = float(np.corrcoef(stick, gyro)[0, 1])
    if abs(to_servo) < 0.3 or abs(to_gyro) < 0.1:
        return 0
    return 1 if to_servo * to_gyro > 0 else -1


def detect_inverted_surfaces(log, aileron_servos):
    """Which of the model's surface commands would move against the FC's
    command. The model is set up for Wingflight's default mixer - S1 +roll,
    S2 -roll, S3 +pitch, S4 +yaw - so +mixer is +command. A real airframe
    reverses servos to suit its linkages; the log's mixer[] is the FC's
    roll/pitch/yaw command before that, and servo[] after, so their sign
    says which way each surface was wired. Without mixer[] the aircraft's own
    response says it: see surface_direction(). Returns the bridge's --invert-*
    options to add."""
    if "servo[0]" in log and "servo[1]" in log:
        s1, s2 = log["servo[0]"].astype(float), log["servo[1]"].astype(float)
        aileron = 0.5 * (s1 + s2) if aileron_servos == "same" else 0.5 * (s1 - s2)
    else:
        aileron = None
    axes = (("--invert-aileron", aileron, "mixer[0]"),
            ("--invert-elevator", log["servo[2]"].astype(float) if "servo[2]" in log else None, "mixer[1]"),
            ("--invert-rudder", log["servo[3]"].astype(float) if "servo[3]" in log else None, "mixer[2]"))
    inverted = []
    for k, (option, command, mixer) in enumerate(axes):
        if command is None:
            continue
        if mixer not in log:
            if surface_direction(log, command, k) < 0:
                inverted.append(option)
            continue
        dc, dm = np.diff(command), np.diff(log[mixer].astype(float))
        if np.dot(dc, dc) == 0 or np.dot(dm, dm) == 0:
            continue
        corr = float(np.dot(dc, dm)) / math.sqrt(float(np.dot(dc, dc)) * float(np.dot(dm, dm)))
        if corr < -0.5:
            inverted.append(option)
    return inverted


def seed_from_log(fdm, cfg, track, k, psi_offset, body_vel_fps):
    """Put the model at the log's attitude, rates and height at sample k,
    flying at body_vel_fps (u, v, w). Prop RPM and actuator positions carry
    over run_ic(), so a mid-flight re-seed leaves the motor spinning - as long
    as nothing sets propulsion/set-running again, which stops the prop."""
    ground_cg_ft = bridge.profile(cfg.aircraft, "ground_ic")[0]
    h_agl_ft = max(ground_cg_ft, ground_cg_ft + track.alt_m[k] / bridge.FT_TO_M)
    fdm["ic/lat-geod-deg"] = cfg.lat_deg
    fdm["ic/long-gc-deg"] = cfg.lon_deg
    fdm["ic/terrain-elevation-ft"] = cfg.terrain_elevation_ft
    fdm["ic/h-agl-ft"] = h_agl_ft
    # Attitude before velocity: the body-axis velocities are then taken in
    # the new attitude, so the model keeps its angle of attack and sideslip.
    fdm["ic/phi-deg"] = track.phi[k]
    fdm["ic/theta-deg"] = track.theta[k]
    fdm["ic/psi-true-deg"] = (track.psi[k] + psi_offset) % 360.0
    fdm["ic/u-fps"], fdm["ic/v-fps"], fdm["ic/w-fps"] = body_vel_fps
    fdm["ic/p-rad_sec"] = math.radians(track.p[k])
    fdm["ic/q-rad_sec"] = math.radians(track.q[k])
    fdm["ic/r-rad_sec"] = math.radians(track.r[k])
    fdm.run_ic()


def spin_up(fdm, cfg, throttle, seconds=1.5):
    """Start the engine and bring the prop to the RPM this throttle holds,
    then put the model back at the initial conditions (which keeps the RPM):
    otherwise an air start begins with a stopped prop, and its spin-up
    torque rolls the model."""
    if cfg.no_engine_start:
        return
    fdm["propulsion/set-running"] = -1
    fdm["fcs/throttle-cmd-norm"] = throttle
    for _ in range(int(seconds * cfg.rate * cfg.substeps)):
        fdm.run()
    fdm.run_ic()


def body_velocity(fdm):
    return (fdm.get_property_value("velocities/u-fps"),
            fdm.get_property_value("velocities/v-fps"),
            fdm.get_property_value("velocities/w-fps"))


# Below this GPS speed (hover, prop hang, on the ground) the speed says
# nothing about the airflow direction, and a re-seed keeps the model's own.
GPS_MIN_SPEED_MPS = 3.0


def seed_velocity(track, k, model_vel, fallback_vel):
    """Body velocity (u, v, w fps) to re-seed with at sample k: the model's
    own direction (its alpha and beta) at the logged GPS speed when the log
    has one, else the model's own velocity, else fallback_vel."""
    speed = track.gps_speed_mps[k] if track.has_gps else float("nan")
    if not math.isfinite(speed) or speed < GPS_MIN_SPEED_MPS:
        return model_vel if model_vel is not None else fallback_vel
    fps = speed / bridge.FT_TO_M
    if model_vel is None:
        return (fps, 0.0, 0.0)
    norm = math.sqrt(sum(v * v for v in model_vel))
    if norm < GPS_MIN_SPEED_MPS / bridge.FT_TO_M:
        return (fps, 0.0, 0.0)
    return tuple(v * fps / norm for v in model_vel)


class Window:
    """Error statistics for one open-loop stretch (the whole replay, or the
    time between two re-seeds)."""

    def __init__(self, index, t0):
        self.index, self.t0 = index, t0
        self.t1 = t0
        self.log_rates = []
        self.sim_rates = []
        self.held_s = None      # time until the attitude left DIVERGED_ATTITUDE_DEG
        self.crashed = False

    def add(self, t, log_pqr, sim_pqr, att_err_deg):
        self.t1 = t
        self.log_rates.append(log_pqr)
        self.sim_rates.append(sim_pqr)
        if self.held_s is None and att_err_deg > DIVERGED_ATTITUDE_DEG:
            self.held_s = t - self.t0


def summarize(windows, track_rates, sim_rates):
    """Per-axis rate agreement over the whole replay: RMS error, the logged
    rate's own RMS for scale, correlation and the best-fit gain sim/log."""
    lines = []
    if len(sim_rates) < 2:
        return ["  (too short to compare)"]
    log_a = np.array(track_rates)
    sim_a = np.array(sim_rates)
    ok = np.all(np.isfinite(sim_a), axis=1)
    log_a, sim_a = log_a[ok], sim_a[ok]
    lines.append("  axis   log RMS   model RMS   error RMS   corr   gain model/log")
    for i, axis in enumerate(("p roll ", "q pitch", "r yaw  ")):
        lg, sm = log_a[:, i], sim_a[:, i]
        err = math.sqrt(float(np.mean((sm - lg) ** 2)))
        corr = float(np.corrcoef(lg, sm)[0, 1]) if np.std(lg) > 0 and np.std(sm) > 0 else float("nan")
        gain = float(np.dot(lg, sm) / np.dot(lg, lg)) if np.dot(lg, lg) > 0 else float("nan")
        lines.append(f"  {axis} {math.sqrt(float(np.mean(lg * lg))):7.1f}   {math.sqrt(float(np.mean(sm * sm))):9.1f}   "
                     f"{err:9.1f}   {corr:5.2f}   {gain:5.2f}          (deg/s)")
    held = [w.held_s for w in windows if w.held_s is not None]
    lengths = [w.t1 - w.t0 for w in windows]
    if len(windows) > 1:
        kept = sum(1 for w in windows if w.held_s is None and not w.crashed)
        lines.append(f"  {len(windows)} windows of {np.median(lengths):.1f} s: attitude stayed within "
                     f"{DIVERGED_ATTITUDE_DEG:.0f} deg of the log for the whole window in {kept}; "
                     + (f"median time to diverge in the others {np.median(held):.1f} s" if held else "none diverged"))
    elif windows:
        w = windows[0]
        lines.append("  attitude " + (f"left {DIVERGED_ATTITUDE_DEG:.0f} deg of the log after {w.held_s:.1f} s"
                                      if w.held_s is not None else
                                      f"stayed within {DIVERGED_ATTITUDE_DEG:.0f} deg of the log throughout"))
    crashed = [w for w in windows if w.crashed]
    if crashed:
        lines.append(f"  the model crashed or went out of range in {len(crashed)} window(s), first at "
                     f"t={crashed[0].t1:.1f} s")
    return lines


CSV_COLUMNS = (
    "t_s,window,servo0_us,servo1_us,servo2_us,servo3_us,servo4_us,servo5_us,throttle,"
    "log_p_dps,log_q_dps,log_r_dps,sim_p_dps,sim_q_dps,sim_r_dps,"
    "log_phi_deg,log_theta_deg,log_dpsi_deg,sim_phi_deg,sim_theta_deg,sim_dpsi_deg,"
    "log_alt_m,sim_alt_m,sim_airspeed_mps,sim_alpha_deg,sim_beta_deg,"
    "aileron_cmd,elevator_cmd,rudder_cmd,log_gps_speed_mps"
)


def make_fdm(cfg):
    fdm = bridge.jsbsim.FGFDMExec(None)
    fdm.set_dt(1.0 / cfg.rate / cfg.substeps)
    if cfg.flightgear:
        fdm.set_output_directive(bridge.write_flightgear_output_directive(cfg.fg_host, cfg.fg_port, cfg.fg_rate))
        print(f"[replay] FlightGear output -> {cfg.fg_host}:{cfg.fg_port} @ {cfg.fg_rate:g} Hz. Without "
              f"sitl\\launch.ps1 -FgfsPath, start FlightGear with:\n"
              f"  fgfs --aircraft={cfg.fg_aircraft} --fdm=null "
              f"--native-fdm=socket,in,{int(cfg.fg_rate)},,{cfg.fg_port},udp "
              f"--lat={cfg.lat_deg} --lon={cfg.lon_deg} --altitude={cfg.terrain_elevation_ft} "
              f"--timeofday=noon --disable-real-weather-fetch --disable-clouds3d")
    if os.path.isfile(os.path.join(bridge.REPO_AIRCRAFT_DIR, cfg.aircraft, cfg.aircraft + ".xml")):
        fdm.set_aircraft_path(bridge.REPO_AIRCRAFT_DIR)
    if not fdm.load_model(cfg.aircraft):
        sys.exit(f"[replay] failed to load JSBSim aircraft model '{cfg.aircraft}'")
    return fdm


def replay(track, cfg, init="auto", resync_s=0.0, csv_path=None, speed=0.0):
    """Fly the model through track's servo and motor outputs. Returns
    (windows, logged rates, model rates) for summarize()."""
    dt = 1.0 / cfg.rate
    start = init
    if start == "auto":
        start = "ground" if track.at_rest(0, dt) else "air"
    cfg.start = start

    fdm = make_fdm(cfg)
    # The model flies from the configured runway heading; the log's heading
    # is mapped onto it, so a re-seed turns the model the way the log turned.
    psi_offset = cfg.heading_deg - track.psi[0]
    air_vel = (cfg.airspeed_kts * 1.68781, 0.0, 0.0)
    if track.has_gps:
        print("[replay] the log has GPS: air starts and re-seeds take the logged GPS speed "
              f"(--airspeed-kts only below {GPS_MIN_SPEED_MPS:g} m/s)")
    if start == "ground":
        # Quietly: the bridge's own message here tells a pilot to arm.
        with contextlib.redirect_stdout(io.StringIO()):
            bridge.apply_initial_conditions(fdm, cfg)
        print("[replay] ground start on the runway, as the log begins at rest")
    else:
        vel = seed_velocity(track, 0, None, air_vel)
        seed_from_log(fdm, cfg, track, 0, psi_offset, vel)
        spin_up(fdm, cfg, track.throttle[0])
        speed_text = (f"{vel[0] * bridge.FT_TO_M:.1f} m/s from GPS" if vel is not air_vel else
                      f"{cfg.airspeed_kts:g} kts (the log has no airspeed - set --airspeed-kts)")
        print(f"[replay] air start at the log's attitude and {track.alt_m[0]:.1f} m baro height, {speed_text}")

    scale = bridge.SurfaceScaler(cfg.servo_min, cfg.servo_mid, cfg.servo_max)
    state = bridge.ActuatorState((bridge.S_FLAP_LEFT, bridge.S_FLAP_RIGHT) if cfg.flaps else ())
    environment = bridge.Environment(fdm, cfg)
    crash = bridge.CrashDetector()
    csv = None
    if csv_path:
        csv = open(csv_path, "w", encoding="utf-8")
        csv.write(CSV_COLUMNS + "\n")

    t_from = track.t[0]
    windows = [Window(1, t_from)]
    all_log, all_sim = [], []
    alive = True
    next_resync = t_from + resync_s if resync_s > 0 else float("inf")
    # The model's heading change since the start, unwrapped step by step.
    sim_psi_prev = fdm.get_property_value("attitude/psi-deg")
    sim_dpsi = 0.0
    wall0 = time.monotonic()
    next_status = wall0 + 2.0
    ground_cg_m = bridge.profile(cfg.aircraft, "ground_ic")[0] * bridge.FT_TO_M
    nan3 = (float("nan"),) * 3
    try:
        for k in range(len(track)):
            t = track.t[k]
            if t >= next_resync - 1e-9:
                next_resync += resync_s
                vel = seed_velocity(track, k, body_velocity(fdm) if alive else None, air_vel)
                seed_from_log(fdm, cfg, track, k, psi_offset, vel)
                sim_psi_prev = fdm.get_property_value("attitude/psi-deg")
                sim_dpsi = track.psi[k] - track.psi[0]
                crash.reset()
                alive = True
                windows.append(Window(len(windows) + 1, t))

            # Compare first - the model's state now against the log's sample
            # for the same instant - then step on to the next one.
            log_pqr = (track.p[k], track.q[k], track.r[k])
            log_att = (track.phi[k], track.theta[k], track.psi[k] - track.psi[0])
            if alive:
                sim_pqr = tuple(math.degrees(fdm.get_property_value(f"velocities/{a}-rad_sec")) for a in "pqr")
                psi = fdm.get_property_value("attitude/psi-deg")
                sim_dpsi += wrap180(psi - sim_psi_prev)
                sim_psi_prev = psi
                sim_att = (fdm.get_property_value("attitude/phi-deg"), fdm.get_property_value("attitude/theta-deg"),
                           sim_dpsi)
                att_err = max(abs(wrap180(sim_att[0] - log_att[0])), abs(sim_att[1] - log_att[1]),
                              abs(wrap180(sim_att[2] - log_att[2])))
                windows[-1].add(t, log_pqr, sim_pqr, att_err)
                all_log.append(log_pqr)
                all_sim.append(sim_pqr)
                sim_alt = fdm.get_property_value("position/h-agl-ft") * bridge.FT_TO_M - ground_cg_m
                airspeed = fdm.get_property_value("velocities/vt-fps") * bridge.FT_TO_M
                alpha = fdm.get_property_value("aero/alpha-deg")
                beta = fdm.get_property_value("aero/beta-deg")
            else:
                sim_pqr = sim_att = nan3
                sim_alt = airspeed = alpha = beta = float("nan")

            cmds = nan3
            if alive:
                state.servo = list(track.servo[k])
                state.motor_speed = [track.throttle[k], 0.0, 0.0, 0.0]
                environment.update(bridge.apply_actuators(fdm, state, scale, cfg), dt)
                cmds = tuple(fdm.get_property_value(f"fcs/{s}-cmd-norm") for s in ("aileron", "elevator", "rudder"))
                for _ in range(cfg.substeps):
                    fdm.run()
                if crash.update(fdm) or not bridge.state_is_sane(fdm, cfg.min_agl_ft):
                    alive = False
                    windows[-1].crashed = True
                    print(f"[replay] t={t:7.2f}s the model crashed or left its valid range"
                          + (" - waiting for the next re-seed" if resync_s > 0 else " - stopping"))

            if csv:
                row = [t, windows[-1].index, *track.servo[k, :6], track.throttle[k], *log_pqr, *sim_pqr,
                       *log_att, *sim_att, track.alt_m[k], sim_alt, airspeed, alpha, beta, *cmds,
                       float(track.gps_speed_mps[k])]
                csv.write(",".join(f"{v:.4g}" if isinstance(v, float) else str(v) for v in row) + "\n")
            if not alive and resync_s <= 0:
                break

            now = time.monotonic()
            if speed > 0:
                sleep_for = wall0 + (t - t_from) / speed - now
                if sleep_for > 0:
                    time.sleep(sleep_for)
            if now >= next_status:
                next_status = now + 2.0
                print(f"[replay] t={t:7.2f}s thr={track.throttle[k]:.2f} "
                      f"p/q/r log {log_pqr[0]:+6.0f}/{log_pqr[1]:+6.0f}/{log_pqr[2]:+6.0f} "
                      f"model {sim_pqr[0]:+6.0f}/{sim_pqr[1]:+6.0f}/{sim_pqr[2]:+6.0f} deg/s  "
                      f"alt log {track.alt_m[k]:5.1f} model {sim_alt:5.1f} m  ias {airspeed:4.1f} m/s")
    except KeyboardInterrupt:
        print("\n[replay] interrupted")
    finally:
        if csv:
            csv.close()
    return windows, all_log, all_sim


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bbl", help="Blackbox log file (.bbl)")
    parser.add_argument("--list", action="store_true", help="List the logs in the file and exit")
    parser.add_argument("--log", type=int, default=1, help="Which log in the file, 1-based as Blackbox Explorer "
                                                           "numbers them (default: 1)")
    parser.add_argument("--from-s", type=float, default=0.0, help="Start this many seconds into the log (default: 0)")
    parser.add_argument("--duration-s", type=float, default=None, help="Replay this many seconds (default: to the end)")
    parser.add_argument("--init", choices=["auto", "ground", "air"], default="auto",
                        help="Start on the runway, or in the air at the log's attitude, rates and baro height. "
                             "auto (default): ground if the log is at rest there (armed on the ground), else air")
    parser.add_argument("--resync", type=float, default=0.0, metavar="S",
                        help="Re-seed the model's attitude, rates and height from the log every S seconds "
                             "(default: 0 = never, one open-loop run)")
    parser.add_argument("--csv", default=None,
                        help=f"CSV to write (default: {DEFAULT_CSV_DIR}\\<log file>_log<N>.csv); 'none' to skip")
    parser.add_argument("--speed", type=float, default=None,
                        help="Pace the replay at this multiple of real time (default: 1 with --flightgear, "
                             "else as fast as possible)")
    parser.add_argument("--no-auto-signs", action="store_true",
                        help="Don't add --invert-aileron/-elevator/-rudder from the log (by default a surface whose "
                             "logged servo moves against the FC's mixer command is inverted, so the model gets the "
                             "FC's intent whatever the real airframe's servo reversal)")
    parser.add_argument("--log-wind", type=float, nargs=2, default=None, metavar=("N", "E"),
                        help="Wind velocity during the logged flight, m/s towards north and east: taken off the GPS "
                             "velocity, so air starts and re-seeds fly at airspeed instead of ground speed")
    parser.add_argument("--no-cache", action="store_true", help="Decode the log afresh instead of using the cache")
    args, bridge_argv = parser.parse_known_args(argv)
    return args, bridge_argv


def main():
    args, bridge_argv = parse_args()
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass

    if args.list:
        for n, start, end, headers in blackbox_log.list_logs(args.bbl):
            log = blackbox_log.read_log(args.bbl, n, use_cache=not args.no_cache)
            print(f"{n:3d}. {headers.get('Log start datetime', '?'):30s} {log.duration_s:7.1f} s  "
                  f"{headers.get('Craft name', '') or '-'}")
        return 0

    print(f"[replay] decoding {args.bbl} log {args.log} ...")
    log = blackbox_log.read_log(args.bbl, args.log, use_cache=not args.no_cache)
    if log.stats["frames"] < 2:
        sys.exit("[replay] the log has no flight data")
    if not any(f"servo[{i}]" in log for i in range(8)):
        sys.exit("[replay] the log has no servo[] fields - set blackbox_log_servo on the FC to record them")

    if "--aileron-servos" not in bridge_argv:
        detected = detect_aileron_servos(log)
        if detected:
            bridge_argv += ["--aileron-servos", detected]
            print(f"[replay] S1/S2 move {'together' if detected == 'same' else 'opposite'} in the log: "
                  f"--aileron-servos {detected}")
    if not args.no_auto_signs and not any(a.startswith("--invert-") for a in bridge_argv):
        aileron_servos = bridge_argv[bridge_argv.index("--aileron-servos") + 1]             if "--aileron-servos" in bridge_argv else "opposite"
        inverted = detect_inverted_surfaces(log, aileron_servos)
        if inverted:
            bridge_argv += inverted
            against = "the FC's mixer command" if "mixer[0]" in log else "the model's surfaces (judged by the gyro)"
            print(f"[replay] the log's servos move against {against} there: {' '.join(inverted)}")
    cfg = bridge.parse_args(bridge_argv)
    dt = 1.0 / cfg.rate
    if "--start" in bridge_argv:
        print("[replay] ignoring --start: use --init ground|air")

    t_from = max(0.0, args.from_s)
    t_to = log.duration_s if args.duration_s is None else min(log.duration_s, t_from + args.duration_s)
    if t_to - t_from < 2 * dt:
        sys.exit(f"[replay] nothing to replay: the log is {log.duration_s:.1f} s long")
    track = LogTrack(log, t_from, t_to, dt, args.log_wind)
    if track.throttle_servo:
        index, zero_us, full_us = track.throttle_servo
        print(f"[replay] no motor[0] in the log: S{index + 1} follows the throttle stick, "
              f"{zero_us:.0f}-{full_us:.0f} us as 0-100 %")
    elif not track.has_motor:
        print("[replay] WARNING: no motor[0] in the log - replaying at zero throttle")
    if not track.has_alt:
        print("[replay] no baro altitude in the log - air starts and re-seeds use the model's ground height")

    csv_path = args.csv
    if csv_path is None:
        os.makedirs(DEFAULT_CSV_DIR, exist_ok=True)
        window = "" if t_from == 0 and args.duration_s is None else f"_{t_from:g}-{t_to:g}s"
        csv_path = os.path.join(DEFAULT_CSV_DIR,
                                f"{os.path.splitext(os.path.basename(args.bbl))[0]}_log{args.log}{window}.csv")
    if csv_path.lower() == "none":
        csv_path = None

    speed = args.speed if args.speed is not None else (1.0 if cfg.flightgear else 0.0)
    print(f"[replay] {cfg.aircraft}: log {args.log} from {t_from:.1f} s to {t_to:.1f} s "
          f"({len(track)} steps at {cfg.rate:g} Hz x{cfg.substeps}), "
          f"servos {', '.join(f'S{i + 1}' for i in track.servo_logged)}, aileron servos {cfg.aileron_servos}, "
          f"resync {'every %g s' % args.resync if args.resync > 0 else 'off'}, "
          + (f"{speed:g}x real time" if speed > 0 else "as fast as possible"))

    windows, all_log, all_sim = replay(track, cfg, args.init, args.resync, csv_path, speed)
    print(f"[replay] model vs log, {windows[-1].t1 - t_from:.1f} s replayed:")
    for line in summarize(windows, all_log, all_sim):
        print(line)
    if csv_path:
        print(f"[replay] wrote {csv_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
