#!/usr/bin/env python
"""Checks for the blackbox replay (sitl/replay_blackbox.py, sitl/blackbox_log.py).
No SITL, no FlightGear.

1. Round trip: fly the model with known servo inputs, record the flight the
   way the FC logs it (servo us, FC gyro signs, decidegree attitude with
   pitch negative nose-up, cm altitude, the mixer command before servo
   reversal), replay that through replay_blackbox and require the model's
   rates to match the recording. Done twice: with Wingflight's default
   mixer, and with a real-airframe wiring (both aileron servos on one
   signal, reversed) that the replay has to detect from the log on its own.
   A third run logs GPS (5 Hz ground speed, as blackbox_log_gps records it)
   and gives the replay a wrong --airspeed-kts: it has to take the GPS speed
   instead, or its air start flies at the wrong speed.
   A fourth log is as an FC without motor[] and mixer[] writes it, with the
   ESC on servo output S5 and the rudder stick reversed: throttle and surface
   directions have to come from the servos, the sticks and the gyro.
2. Decoder: if bbl_logs/ holds logs, every log in every file decodes without
   losing sync, with steadily increasing time.

Usage:
    work/venv/Scripts/python.exe tests/replay_check.py
"""
import glob
import math
import os
import sys

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "sitl"))
import blackbox_log  # noqa: E402
import jsbsim_bridge as jb  # noqa: E402
import replay_blackbox as rb  # noqa: E402

RATE = 120.0
DURATION_S = 20.0
RESYNC_S = 2.0
FT_M = jb.FT_TO_M
GPS_RATE = 5.0
WRONG_AIRSPEED_KTS = 10.0


class RecordedLog:
    """The slice of blackbox_log.Log that the replay reads."""

    def __init__(self, fields, gps_time_us=(), gps=None):
        self.main = {k: np.array(v, dtype=np.int64) for k, v in fields.items()}
        self.gps_time_us = np.array(gps_time_us, dtype=np.int64)
        self.gps = {k: np.array(v, dtype=np.int64) for k, v in (gps or {}).items()}

    @property
    def has_gps(self):
        return len(self.gps_time_us) > 0

    @property
    def time_us(self):
        return self.main["time"]

    gps_at = blackbox_log.Log.gps_at

    def __getitem__(self, name):
        return self.main[name]

    def __contains__(self, name):
        return name in self.main

    @property
    def time_s(self):
        return self.main["time"] * 1e-6


def as_servo_throttle_log(log):
    """The recording as an FC without motor[] and mixer[] would log it: the
    throttle on S5 (1000-2000 us, moving, as any flight's does), the sticks in
    rcCommand (yaw positive nose right), the rudder stick reversed on top."""
    main = dict(log.main)
    stick = {"rcCommand[0]": main["mixer[0]"], "rcCommand[1]": main["mixer[1]"], "rcCommand[2]": main["mixer[2]"]}
    motor = main["motor[0]"]
    for name in ("motor[0]", "mixer[0]", "mixer[1]", "mixer[2]"):
        del main[name]
    main.update(stick)
    main["rcCommand[4]"] = motor
    main["servo[4]"] = 1000 + motor
    return RecordedLog(main)


def check_servo_throttle():
    log = as_servo_throttle_log(fly_and_record("mirrored", ramp=True))
    found = rb.detect_throttle_servo(log)
    aileron = rb.detect_aileron_servos(log)
    inverted = rb.detect_inverted_surfaces(log, aileron or "opposite")
    track = rb.LogTrack(log, 0.0, DURATION_S - 1.0 / RATE, 1.0 / RATE)
    want = np.interp(track.t, log.time_s, log["rcCommand[4]"].astype(float)) / 1000.0
    checks = {
        "S5 found as the throttle": found is not None and found[0] == 4,
        "throttle within 1 %": float(np.max(np.abs(track.throttle - want))) < 0.01,
        "S5 kept off the flaps": bool(np.all(track.servo[:, 4] == 0.0)),
        "mirrored, reversed ailerons found": (aileron, inverted) == ("same", ["--invert-aileron"]),
    }
    for name, good in checks.items():
        print(f"  no motor[]/mixer[]: {name}{'' if good else f'  FAIL ({found}, {aileron}, {inverted})'}")
    return all(checks.values())


def fly_and_record(wiring, gps=False, ramp=False):
    """20 s of smooth random stick motion at 60 % throttle from an air start,
    logged as the FC would. wiring 'default': S1 +roll, S2 -roll; 'mirrored':
    S1 = S2, both -roll (mirrored servos, reversed in the FC). gps: also log
    G frames' ground speed at GPS_RATE. ramp: move the throttle, 45-75 %."""
    cfg = jb.parse_args(["--start", "air", "--no-battery"])
    fdm = rb.make_fdm(cfg)
    jb.apply_initial_conditions(fdm, cfg)
    rb.spin_up(fdm, cfg, 0.6)
    environment = jb.Environment(fdm, cfg)
    scale = jb.SurfaceScaler()
    state = jb.ActuatorState()
    g = fdm.get_property_value
    ground_cg_m = jb.profile(cfg.aircraft, "ground_ic")[0] * FT_M

    n = int(DURATION_S * RATE)
    rng = np.random.default_rng(1)
    smooth = np.ones(30) / 30
    roll, pitch, yaw = (np.convolve(rng.normal(0, s, n), smooth, "same") for s in (150, 120, 150))
    names = ["time", "servo[0]", "servo[1]", "servo[2]", "servo[3]", "motor[0]", "mixer[0]", "mixer[1]", "mixer[2]",
             "gyroADC[0]", "gyroADC[1]", "gyroADC[2]", "attitude[0]", "attitude[1]", "attitude[2]", "altitude",
             "vario"]
    rec = {k: [] for k in names}
    gps_time_us, gps_speed = [], []
    gps_every = int(round(RATE / GPS_RATE))
    for k in range(n):
        if wiring == "default":
            s1, s2 = 1500 + roll[k], 1500 - roll[k]
        else:
            s1 = s2 = 1500 - roll[k]
        motor = round(600 + (150 * math.sin(k / RATE) if ramp else 0))
        servos = [round(s1), round(s2), round(1500 + pitch[k]), round(1500 + yaw[k])]
        row = {
            "time": int(round(k / RATE * 1e6)),
            "servo[0]": servos[0], "servo[1]": servos[1], "servo[2]": servos[2], "servo[3]": servos[3],
            "motor[0]": motor,
            "mixer[0]": round(roll[k] * 2), "mixer[1]": round(pitch[k] * 2), "mixer[2]": round(yaw[k] * 2),
            "gyroADC[0]": round(math.degrees(g("velocities/p-rad_sec"))),
            "gyroADC[1]": round(-math.degrees(g("velocities/q-rad_sec"))),
            "gyroADC[2]": round(-math.degrees(g("velocities/r-rad_sec"))),
            "attitude[0]": round(10 * g("attitude/phi-deg")),
            "attitude[1]": round(-10 * g("attitude/theta-deg")),
            "attitude[2]": round(10 * g("attitude/psi-deg")) % 3600,
            "altitude": round(100 * (g("position/h-agl-ft") * FT_M - ground_cg_m)),
            "vario": round(-100 * g("velocities/v-down-fps") * FT_M),
        }
        for name in names:
            rec[name].append(row[name])
        if gps and k % gps_every == 0:
            gps_time_us.append(row["time"])
            gps_speed.append(round(100 * g("velocities/vg-fps") * FT_M))
        # What the model flew: the default mixer's view of the same command.
        state.servo = [1500 + roll[k], 1500 - roll[k], 1500 + pitch[k], 1500 + yaw[k], 0, 0, 0, 0]
        state.motor_speed = [motor / 1000.0, 0.0, 0.0, 0.0]
        environment.update(jb.apply_actuators(fdm, state, scale, cfg), 1.0 / RATE)
        for _ in range(cfg.substeps):
            fdm.run()
    if gps:
        return RecordedLog(rec, gps_time_us, {"GPS_speed": gps_speed})
    return RecordedLog(rec)


def check_round_trip(wiring, gps=False):
    log = fly_and_record(wiring, gps)
    airspeed_kts = WRONG_AIRSPEED_KTS if gps else jb.profile(jb.DEFAULT_AIRCRAFT, "ic")[1]
    argv = ["--no-battery", "--airspeed-kts", str(airspeed_kts)]
    label = "gps" if gps else wiring
    aileron = rb.detect_aileron_servos(log)
    argv += ["--aileron-servos", aileron] if aileron else []
    inverted = rb.detect_inverted_surfaces(log, aileron or "opposite")
    argv += inverted
    expected = ("opposite", []) if wiring == "default" else ("same", ["--invert-aileron"])
    ok = (aileron, inverted) == expected
    print(f"  {label:8s} wiring detected: aileron servos {aileron}, {' '.join(inverted) or 'no inversion'}"
          f"{'' if ok else f'  FAIL: expected {expected}'}")

    cfg = jb.parse_args(argv)
    track = rb.LogTrack(log, 0.0, DURATION_S - 1.0 / RATE, 1.0 / RATE)
    with open(os.devnull, "w") as quiet:
        stdout, sys.stdout = sys.stdout, quiet
        try:
            windows, logged, model = rb.replay(track, cfg, "air", RESYNC_S)
        finally:
            sys.stdout = stdout
    logged, model = np.array(logged), np.array(model)
    for i, axis in enumerate("pqr"):
        lg, sm = logged[:, i], model[:, i]
        corr = float(np.corrcoef(lg, sm)[0, 1])
        gain = float(np.dot(lg, sm) / np.dot(lg, lg))
        err = math.sqrt(float(np.mean((sm - lg) ** 2)))
        good = corr > 0.99 and 0.95 < gain < 1.05
        ok &= good
        print(f"  {label:8s} {axis}: corr {corr:.3f}, gain {gain:.3f}, error RMS {err:.1f} deg/s"
              f"{'' if good else '  FAIL: want corr > 0.99, gain 0.95..1.05'}")
    diverged = [w for w in windows if w.held_s is not None or w.crashed]
    if diverged:
        ok = False
        print(f"  {label:8s} FAIL: {len(diverged)} of {len(windows)} windows left the recorded attitude")
    return ok


def check_decoder():
    files = sorted(glob.glob(os.path.join(REPO_ROOT, "bbl_logs", "*.bbl")) +
                   glob.glob(os.path.join(REPO_ROOT, "bbl_logs", "*.BBL")))
    files = sorted({os.path.normcase(f): f for f in files}.values())  # *.bbl and *.BBL overlap on Windows
    if not files:
        print("  no logs in bbl_logs/ - skipped")
        return True
    ok = True
    for path in files:
        for n, _, _, _ in blackbox_log.list_logs(path):
            log = blackbox_log.read_log(path, n)
            t = log.time_us
            steady = len(t) > 1 and bool(np.all(np.diff(t) > 0))
            good = log.stats["corrupt"] == 0 and steady
            ok &= good
            if not good:
                print(f"  {os.path.basename(path)} log {n}: FAIL - {log.stats['corrupt']} corrupt spot(s), "
                      f"time {'increasing' if steady else 'NOT increasing'}")
        print(f"  {os.path.basename(path)}: {n} log(s) decoded")
    return ok


def main():
    print("Round trip (model -> recorded log -> replay, re-seeded every %g s):" % RESYNC_S)
    ok = check_round_trip("default")
    ok &= check_round_trip("mirrored")
    ok &= check_round_trip("default", gps=True)
    ok &= check_servo_throttle()
    print("Decoder:")
    ok &= check_decoder()
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
