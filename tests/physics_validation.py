#!/usr/bin/env python
"""Offline flight-physics checks for wingflight_3d_2m (no SITL, no FlightGear).

Runs JSBSim directly through the bridge's own initial-condition and trim code
and prints one line per manoeuvre. The numbers are the "Validation" table in
docs/aircraft-model.md; re-run this after changing the model and update it.

Usage:
    work/venv/Scripts/python.exe tests/physics_validation.py [--only NAME ...]

Control signs (JSBSim): elevator -1 = trailing edge up (nose up), rudder -1 =
nose right, aileron +1 = roll right, throttle 0..1.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sitl"))
import jsbsim_bridge as jb  # noqa: E402

KTS_PER_MPS = 1.0 / 0.514444
DT = 1.0 / 480.0
BRIDGE_DT = 1.0 / 120.0  # battery / wind update rate in the bridge
BATTERY = True  # --no-battery: full pack, no discharge


class Sim:
    def __init__(self, start="air", altitude_ft=3000.0, airspeed_mps=20.0, theta_deg=None,
                 trim=False, wind="off"):
        argv = ["--start", start, "--altitude-ft", str(altitude_ft),
                "--airspeed-kts", str(airspeed_mps * KTS_PER_MPS), "--wind", wind]
        if trim:
            argv.append("--trim")
        if not BATTERY:
            argv.append("--no-battery")
        self.args = jb.parse_args(argv)
        self.fdm = jb.jsbsim.FGFDMExec(None)
        self.fdm.set_dt(DT)
        self.fdm.set_aircraft_path(jb.REPO_AIRCRAFT_DIR)
        self.fdm.load_model(self.args.aircraft)
        jb.apply_initial_conditions(self.fdm, self.args)
        if theta_deg is not None:
            # The air start levels the aircraft (alpha = gamma = 0); re-pitch it.
            self.fdm["ic/theta-deg"] = theta_deg
            self.fdm.run_ic()
        self.environment = jb.Environment(self.fdm, self.args)
        self.throttle = self.fdm["fcs/throttle-cmd-norm"]
        self.t = 0.0

    def __getitem__(self, prop):
        return self.fdm.get_property_value(prop)

    def controls(self, ele=None, ail=None, rud=None, thr=None):
        for name, v in (("elevator", ele), ("aileron", ail), ("rudder", rud)):
            if v is not None:
                self.fdm[f"fcs/{name}-cmd-norm"] = v
        if thr is not None:
            self.throttle = thr

    def run(self, seconds, each=None):
        """Advance in bridge cycles (4 physics steps each); each(sim) per cycle."""
        for _ in range(int(round(seconds / BRIDGE_DT))):
            self.environment.update(self.throttle, BRIDGE_DT)
            for _ in range(4):
                self.fdm.run()
            self.t += BRIDGE_DT
            if each is not None:
                each(self)


def deg(x):
    return math.degrees(x)


def check_static():
    s = Sim(airspeed_mps=0.0, theta_deg=0.0)
    s.controls(thr=1.0)
    s.run(0.4)
    return (f"thrust {s['propulsion/engine/thrust-lbs'] * 0.4536:.1f} kg, "
            f"{s['propulsion/engine/propeller-rpm']:.0f} rpm, {s['propulsion/engine/current-amperes']:.0f} A, "
            f"pack {s.environment.battery_text()}")


def check_trim(v):
    s = Sim(airspeed_mps=v, trim=True)
    thr = s.throttle
    alpha = s["aero/alpha-deg"]
    s.run(5.0)
    return (f"{v:.0f} m/s: alpha {alpha:.1f} deg, throttle {thr:.2f}, "
            f"{s['propulsion/engine/current-amperes']:.1f} A; hands off 5 s: "
            f"dh {(s['position/h-sl-ft'] - 3000) * 0.3048:+.1f} m, phi {s['attitude/phi-deg']:+.1f} deg")


def check_roll_rate():
    out = []
    for v in (15, 25, 35):
        s = Sim(airspeed_mps=v, trim=True)
        s.controls(ail=1.0)
        peak = [0.0]
        s.run(1.0, lambda s: peak.__setitem__(0, max(peak[0], s["velocities/p-rad_sec"])))
        out.append(f"{deg(peak[0]):.0f}")
    return "full aileron at 15/25/35 m/s: " + " / ".join(out) + " deg/s"


def check_snap():
    s = Sim(airspeed_mps=25.0, trim=True)
    s.controls(ele=-1.0, rud=-1.0, ail=1.0)
    rolled = [0.0]
    s.run(1.0, lambda s: rolled.__setitem__(0, rolled[0] + s["velocities/p-rad_sec"] * BRIDGE_DT))
    p_end = s["velocities/p-rad_sec"]
    s.controls(ele=0.0, rud=0.0, ail=0.0)
    s.run(1.0)
    return (f"25 m/s, 1 s full up/right rudder/right aileron: rolled {deg(rolled[0]):.0f} deg, "
            f"p {deg(p_end):.0f} deg/s at release, {deg(s['velocities/p-rad_sec']):.0f} deg/s 1 s after")


def check_snap_no_aileron():
    s = Sim(airspeed_mps=25.0, trim=True)
    s.controls(ele=-1.0, rud=-1.0)
    rolled = [0.0]
    s.run(1.0, lambda s: rolled.__setitem__(0, rolled[0] + s["velocities/p-rad_sec"] * BRIDGE_DT))
    return f"25 m/s, 1 s full up + right rudder only: rolled {deg(rolled[0]):.0f} deg, alpha {s['aero/alpha-deg']:.0f} deg"


def check_spin():
    s = Sim(airspeed_mps=12.0, trim=True)
    s.controls(ele=-1.0, rud=-1.0, thr=0.0)
    s.run(3.0)
    acc = {"r": 0.0, "p": 0.0, "alpha": 0.0, "vz": 0.0, "n": 0}

    def sample(s):
        acc["r"] += s["velocities/r-rad_sec"]
        acc["p"] += s["velocities/p-rad_sec"]
        acc["alpha"] += s["aero/alpha-deg"]
        acc["vz"] += s["velocities/v-down-fps"] * 0.3048
        acc["n"] += 1
    s.run(3.0, sample)
    n = acc["n"]
    s.controls(ele=0.0, rud=0.0)
    recovered = [None]

    def rec(s):
        if recovered[0] is None and abs(s["velocities/r-rad_sec"]) < math.radians(30):
            recovered[0] = s.t - 6.0
    s.run(6.0, rec)
    rec_text = f"{recovered[0]:.1f} s" if recovered[0] is not None else "not within 6 s"
    return (f"12 m/s, idle, full up + right rudder, seconds 3-6: yaw {deg(acc['r'] / n):.0f} deg/s, "
            f"roll {deg(acc['p'] / n):.0f} deg/s, alpha {acc['alpha'] / n:.0f} deg, sink {acc['vz'] / n:.1f} m/s; "
            f"controls neutral -> yaw below 30 deg/s after {rec_text}")


def check_stall():
    s = Sim(airspeed_mps=20.0, trim=True)
    s.controls(thr=0.0)
    ele0 = s["fcs/elevator-cmd-norm"]
    worst = [0.0]

    def ramp(s):
        s.controls(ele=max(-1.0, ele0 - (s.t / 5.0) * (ele0 + 1.0)))
        worst[0] = max(worst[0], abs(s["attitude/phi-deg"]))
    s.run(6.0, ramp)
    return f"idle, elevator ramped to full up over 5 s: max bank {worst[0]:.0f} deg (wing drop)"


def check_hover():
    s = Sim(airspeed_mps=0.0, theta_deg=90.0)
    s.controls(thr=0.62)
    s.run(2.0)
    return (f"hover at 62 % throttle, hands off 2 s: roll {deg(s['velocities/p-rad_sec']):+.0f} deg/s, "
            f"yaw {deg(s['velocities/r-rad_sec']):+.0f} deg/s, climb {-s['velocities/v-down-fps'] * 0.3048:+.1f} m/s")


def check_taxi():
    out = []
    for rud in (0.0, -1.0):
        s = Sim(start="ground")
        s.controls(thr=0.25, rud=rud)
        hdg0 = s["attitude/psi-deg"]
        s.run(2.0)
        dpsi = (s["attitude/psi-deg"] - hdg0 + 180) % 360 - 180
        out.append(f"rudder {rud:+.0f}: {dpsi:+.0f} deg at {s['velocities/vg-fps'] * 0.3048:.1f} m/s")
    return "ground, 25 % throttle, 2 s: " + "; ".join(out)


def check_takeoff_swing():
    s = Sim(start="ground")
    s.controls(thr=1.0)
    hdg0 = s["attitude/psi-deg"]
    s.run(1.0)
    dpsi = (s["attitude/psi-deg"] - hdg0 + 180) % 360 - 180
    return (f"ground, full throttle, no rudder, 1 s: heading {dpsi:+.1f} deg, "
            f"{s['velocities/vg-fps'] * 0.3048:.1f} m/s, height {s['position/h-agl-ft'] * 0.3048:.2f} m")


def check_endurance():
    s = Sim(airspeed_mps=20.0, trim=True)
    thr = s.throttle
    times = []
    t = 0.0
    while t < 1800 and s.environment.battery is not None:
        s.run(10.0)
        t += 10.0
        if s.environment.battery.soc <= 0.2 and not times:
            times.append(t)
        if s.environment.battery.soc <= 0.0:
            break
        s.controls(thr=min(1.0, thr * jb.Battery.NOMINAL_V / max(1.0, s.environment.battery.open_circuit_v())))
    return (f"20 m/s level cruise: 80 % used after {times[0] / 60 if times else float('nan'):.1f} min, "
            f"pack {s.environment.battery_text()} after {t / 60:.1f} min")


def check_wind(level):
    s = Sim(start="ground", wind=level)
    s.run(20.0)
    ground = f"parked 20 s: pitch {s['attitude/theta-deg']:.1f} deg, moved {s['position/distance-from-start-mag-mt']:.1f} m"
    # 60 m above the runway: JSBSim uses its low-altitude gust model below 1000 ft.
    s = Sim(airspeed_mps=20.0, altitude_ft=200.0, trim=True, wind=level)
    stats = {"a": 0.0, "q": 0.0, "n": 0}

    def sample(s):
        stats["a"] = max(stats["a"], abs(s["aero/alpha-deg"] - 2.8))
        stats["q"] = max(stats["q"], abs(s["velocities/q-rad_sec"]))
        stats["n"] += 1
    s.run(20.0, sample)
    return (f"wind {level}: {ground}; trimmed 20 m/s hands off 20 s: max alpha change {stats['a']:.1f} deg, "
            f"max pitch rate {deg(stats['q']):.0f} deg/s, finite {jb.state_is_sane(s.fdm, -1e9)}")


CHECKS = {
    "static": check_static,
    "trim": lambda: "\n   ".join(check_trim(v) for v in (12, 20, 30)),
    "roll": check_roll_rate,
    "snap": check_snap,
    "snap-rudder": check_snap_no_aileron,
    "spin": check_spin,
    "stall": check_stall,
    "hover": check_hover,
    "taxi": check_taxi,
    "takeoff": check_takeoff_swing,
    "endurance": check_endurance,
    "wind": lambda: "\n   ".join(check_wind(w) for w in ("off", "light", "moderate", "strong")),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-battery", action="store_true", help="Run without the battery model")
    parser.add_argument("--only", nargs="*", choices=sorted(CHECKS), help="Run only these checks")
    args = parser.parse_args()
    global BATTERY
    BATTERY = not args.no_battery
    for name in args.only or CHECKS:
        print(f"{name:>11}: {CHECKS[name]()}", flush=True)


if __name__ == "__main__":
    main()
