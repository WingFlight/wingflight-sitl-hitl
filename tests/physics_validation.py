#!/usr/bin/env python
"""Offline flight-physics checks for the repo's JSBSim models (no SITL, no
FlightGear).

Runs JSBSim directly through the bridge's own initial-condition, trim, battery
and wind code and prints one line per manoeuvre. The numbers are the
"Validation" tables in models/docs/aircraft-model.md (wingflight_3d_2m) and
models/docs/edf-jet-model.md (wingflight_edf_jet); re-run this after changing a model
and update the table.

Each aircraft runs the checks that mean something for it: the 3D model gets
snap/spin/hover, the jet gets the thrust-vectoring and spool ones, the 4D
shockflyer gets reversal timing, the gimbal and tail-first flight.

Usage:
    work/venv/Scripts/python.exe tests/physics_validation.py [--only NAME ...]
    work/venv/Scripts/python.exe tests/physics_validation.py --aircraft wingflight_edf_jet

Control signs (JSBSim): elevator -1 = trailing edge up (nose up), rudder -1 =
nose right, aileron +1 = roll right, throttle 0..1. The nozzle follows the
surfaces: tvc-pitch -1 = nose up, tvc-yaw -1 = nose right.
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
AIRCRAFT = jb.DEFAULT_AIRCRAFT  # --aircraft
FPS_PER_MPS = 1.0 / 0.3048


class Sim:
    def __init__(self, start="air", altitude_ft=3000.0, airspeed_mps=20.0, theta_deg=None,
                 trim=False, wind="off"):
        argv = ["--aircraft", AIRCRAFT,
                "--start", start, "--altitude-ft", str(altitude_ft),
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

    def controls(self, ele=None, ail=None, rud=None, thr=None, tvp=None, tvy=None, flap=None):
        for name, v in (("elevator", ele), ("aileron", ail), ("rudder", rud),
                        ("tvc-pitch", tvp), ("tvc-yaw", tvy), ("flap", flap)):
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
    # Held on the tunnel rig rather than free-flying for a fixed time: an EDF
    # needs about a second to spool, and a free-flying model has accelerated
    # away from zero airspeed long before then, so a timed free-flight sample
    # reads whatever the fan happened to have reached.
    s = tunnel(0.0, 1.0, settle=4.0)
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


def check_roll_rate(speeds=(15, 25, 35)):
    out = []
    for v in speeds:
        s = Sim(airspeed_mps=v, trim=True)
        s.controls(ail=1.0)
        peak = [0.0]
        s.run(1.0, lambda s: peak.__setitem__(0, max(peak[0], s["velocities/p-rad_sec"])))
        out.append(f"{deg(peak[0]):.0f}")
    return f"full aileron at {'/'.join(str(v) for v in speeds)} m/s: " + " / ".join(out) + " deg/s"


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


def check_spin(throttle=0.0):
    """Entered at idle; with throttle > 0, power goes on after 1.5 s, as a pilot
    flies a power spin. |roll/yaw| and the nose attitude are what the logged
    real 3D spins give scale-free (docs/blackbox-physics.md): 1.15-1.36,
    nose 46-56 deg down, with the ailerons neutral."""
    s = Sim(airspeed_mps=12.0, trim=True)
    s.controls(ele=-1.0, rud=-1.0, thr=0.0)
    s.run(1.5)
    s.controls(thr=throttle)
    s.run(1.5)
    acc = {"r": 0.0, "p": 0.0, "alpha": 0.0, "theta": 0.0, "vz": 0.0, "n": 0}

    def sample(s):
        acc["r"] += s["velocities/r-rad_sec"]
        acc["p"] += s["velocities/p-rad_sec"]
        acc["alpha"] += s["aero/alpha-deg"]
        acc["theta"] += s["attitude/theta-deg"]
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
    power = "idle" if throttle == 0.0 else f"idle entry, then {throttle:.0%} power"
    ratio = abs(acc["p"] / acc["r"]) if acc["r"] else float("inf")
    return (f"12 m/s, {power}, full up + right rudder, seconds 3-6: yaw {deg(acc['r'] / n):.0f} deg/s, "
            f"roll {deg(acc['p'] / n):.0f} deg/s (|roll/yaw| {ratio:.2f}), alpha {acc['alpha'] / n:.0f} deg, "
            f"nose {-acc['theta'] / n:.0f} deg down, sink {acc['vz'] / n:.1f} m/s; "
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


def check_endurance(cruise_mps=20.0):
    s = Sim(airspeed_mps=cruise_mps, trim=True)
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
        s.controls(thr=min(1.0, thr * s.environment.battery.nominal_v / max(1.0, s.environment.battery.open_circuit_v())))
    # An efficient airframe can outlast the 30 min cap, so say so rather than
    # printing a nan: "not reached" is a result, not a missing number.
    used80 = f"{times[0] / 60:.1f} min" if times else f"not within {t / 60:.0f} min"
    return (f"{cruise_mps:.0f} m/s level cruise: 80 % used after {used80}, "
            f"pack {s.environment.battery_text()} after {t / 60:.1f} min")


def check_wind(level, cruise_mps=20.0, trim_alpha_deg=2.8):
    s = Sim(start="ground", wind=level)
    s.run(20.0)
    ground = f"parked 20 s: pitch {s['attitude/theta-deg']:.1f} deg, moved {s['position/distance-from-start-mag-mt']:.1f} m"
    # 60 m above the runway: JSBSim uses its low-altitude gust model below 1000 ft.
    s = Sim(airspeed_mps=cruise_mps, altitude_ft=200.0, trim=True, wind=level)
    stats = {"a": 0.0, "q": 0.0, "n": 0}

    def sample(s):
        stats["a"] = max(stats["a"], abs(s["aero/alpha-deg"] - trim_alpha_deg))
        stats["q"] = max(stats["q"], abs(s["velocities/q-rad_sec"]))
        stats["n"] += 1
    s.run(20.0, sample)
    return (f"wind {level}: {ground}; trimmed {cruise_mps:.0f} m/s hands off 20 s: max alpha change {stats['a']:.1f} deg, "
            f"max pitch rate {deg(stats['q']):.0f} deg/s, finite {jb.state_is_sane(s.fdm, -1e9)}")


# --- Thrust-vectoring checks (wingflight_edf_jet) ---------------------------
#
# These use a wind tunnel rather than free flight: hold the airframe with
# forces/hold-down and blow air over it with atmosphere/wind-*-fps. Free-flight
# rate measurements are useless here - at 40 m/s the airframe pitches far
# enough within one servo travel time that Cm_alpha and pitch damping swamp the
# control moment being measured, and at low speed full thrust accelerates it
# straight out of the test point. Held, alpha and airspeed stay exactly where
# they were put, so a measured control moment is the moment it really makes.

def tunnel(airspeed_mps, throttle, settle=3.0, alpha_deg=0.0, tail_first=False, **ctrl):
    """Held on the rig at a chosen alpha. Held means held: with the wind along
    the heading and nothing free to move, the airframe sits at exactly the
    alpha it was pitched to, so alpha_deg is both the input and the check.
    tail_first blows the wind from behind instead (alpha 180 deg), for a 4D
    aircraft flying backwards."""
    s = Sim(airspeed_mps=0.0, theta_deg=alpha_deg)
    s.fdm["forces/hold-down"] = 1
    s.controls(thr=throttle, **ctrl)
    # The wind has to blow along the aircraft's heading, not along north: the
    # default start heading is KSFO 28R (297.9 deg), so a due-north wind would
    # put the airframe at 62 deg of sideslip and every measurement would be
    # taken in separated flow. Resolved this way, alpha is the pitch attitude
    # the rig was set to and beta stays 0.
    hdg = math.radians(s.args.heading_deg)
    wind_fps = -airspeed_mps * FPS_PER_MPS  # stationary airframe + headwind = airspeed
    if tail_first:
        wind_fps = -wind_fps
    s.rig_wind = (wind_fps * math.cos(hdg), wind_fps * math.sin(hdg))
    rig_run(s, settle)
    want_alpha = (alpha_deg + 360.0) % 360.0 - 180.0 if tail_first else alpha_deg
    alpha_err = abs((s["aero/alpha-deg"] - want_alpha + 180.0) % 360.0 - 180.0)
    if airspeed_mps > 0.5 and max(alpha_err, abs(s["aero/beta-deg"])) > 0.5:
        raise AssertionError(
            f"wind tunnel is not aligned: alpha {s['aero/alpha-deg']:.1f} deg "
            f"(wanted {alpha_deg:.1f}), beta {s['aero/beta-deg']:.1f} deg "
            f"at {airspeed_mps:.0f} m/s")
    return s


def rig_run(s, seconds, each=None):
    """Keep a tunnel() rig running: same wind, still held, no gusts, no discharge."""
    wn, we = s.rig_wind
    for _ in range(int(round(seconds / BRIDGE_DT))):
        s.environment.update(s.throttle, 0.0)  # dt 0: no gusts, no discharge
        s.fdm["atmosphere/wind-north-fps"] = wn
        s.fdm["atmosphere/wind-east-fps"] = we
        for _ in range(4):
            s.fdm.run()
        s.t += BRIDGE_DT
        if each is not None:
            each(s)


def tunnel_moments(airspeed_mps, throttle, tail_first=False, **ctrl):
    """(roll, pitch, yaw) moment about the CG in Nm, baseline subtracted."""
    base = tunnel(airspeed_mps, throttle, tail_first=tail_first)
    test = tunnel(airspeed_mps, throttle, tail_first=tail_first, **ctrl)
    return tuple((test[k] - base[k]) * 1.3558 for k in
                 ("moments/l-total-lbsft", "moments/m-total-lbsft", "moments/n-total-lbsft"))


def check_tvc_authority():
    """Where the nozzle stops being the strongest control and the surfaces take
    over. That crossover is the reason the nozzle needs its own PID loop."""
    out = []
    for v in (0.0, 10.0, 20.0, 30.0, 45.0):
        _, m_ele, _ = tunnel_moments(v, 1.0, ele=1.0)
        _, m_noz, _ = tunnel_moments(v, 1.0, tvp=1.0)
        _, _, n_rud = tunnel_moments(v, 1.0, rud=1.0)
        _, _, n_noz = tunnel_moments(v, 1.0, tvy=1.0)
        out.append(f"{v:.0f} m/s: pitch elevator {m_ele:+.1f} / nozzle {m_noz:+.1f} Nm, "
                   f"yaw rudder {n_rud:+.1f} / nozzle {n_noz:+.1f} Nm")
    return "full deflection, 100 % throttle:\n   " + "\n   ".join(out)


def check_tvc_signs():
    """The nozzle must push the same way as the surface beside it, or the FC
    mixer preset would need opposite weights for S3/S5 and S4/S6."""
    _, m_ele, _ = tunnel_moments(25.0, 1.0, ele=1.0)
    _, m_noz, _ = tunnel_moments(25.0, 1.0, tvp=1.0)
    _, _, n_rud = tunnel_moments(25.0, 1.0, rud=1.0)
    _, _, n_noz = tunnel_moments(25.0, 1.0, tvy=1.0)
    l_ail, _, _ = tunnel_moments(25.0, 1.0, ail=1.0)
    ok = (m_ele < 0 and m_noz < 0 and n_rud < 0 and n_noz < 0 and l_ail > 0)
    return (f"+1 at 25 m/s: elevator {m_ele:+.1f} and nozzle {m_noz:+.1f} Nm (both nose down), "
            f"rudder {n_rud:+.1f} and nozzle {n_noz:+.1f} Nm (both nose left), "
            f"aileron {l_ail:+.1f} Nm (roll right) -> {'AGREE' if ok else 'MISMATCH'}")


def check_tvc_throttle():
    """Nozzle authority follows thrust, not airspeed. At idle it has none -
    which is what the TV loop would be integrating against on a glide."""
    out = []
    for thr in (0.0, 0.25, 0.5, 0.75, 1.0):
        base = tunnel(20.0, thr)
        _, m, _ = tunnel_moments(20.0, thr, tvp=1.0)
        out.append(f"{thr * 100:.0f} %: {base['propulsion/engine/thrust-lbs'] * 4.4482:.0f} N, {m:+.1f} Nm")
    return "nozzle pitch moment at 20 m/s vs throttle - " + "; ".join(out)


def check_surfaces_at_rest():
    """With no prop wash the surfaces are dead at zero airspeed. That is the
    model's defining property, so it gets an explicit check."""
    _, m_ele, _ = tunnel_moments(0.0, 1.0, ele=1.0)
    _, _, n_rud = tunnel_moments(0.0, 1.0, rud=1.0)
    l_ail, _, _ = tunnel_moments(0.0, 1.0, ail=1.0)
    _, m_noz, _ = tunnel_moments(0.0, 1.0, tvp=1.0)
    return (f"zero airspeed, 100 % throttle: elevator {m_ele:+.2f}, rudder {n_rud:+.2f}, "
            f"aileron {l_ail:+.2f} Nm - all dead, no prop wash; nozzle {m_noz:+.1f} Nm")


def check_spool():
    """Spool lag is what makes an EDF an EDF, and it puts a delay in the
    strongest pitch actuator the TV loop has."""
    full_rpm = tunnel(0.0, 1.0, settle=5.0)["propulsion/engine/propeller-rpm"]
    s = tunnel(0.0, 0.10, settle=4.0)
    idle_rpm = s["propulsion/engine/propeller-rpm"]

    def ramp(sim, target, done):
        sim.controls(thr=target)
        peak_i, t = 0.0, None
        for i in range(int(round(5.0 / BRIDGE_DT))):
            sim.environment.update(sim.throttle, 0.0)
            sim.fdm["atmosphere/wind-north-fps"] = 0.0
            for _ in range(4):
                sim.fdm.run()
            peak_i = max(peak_i, sim["propulsion/engine/current-amperes"])
            if t is None and done(sim["propulsion/engine/propeller-rpm"]):
                t = i * BRIDGE_DT
        return t, peak_i

    up, peak_up = ramp(s, 1.0, lambda r: r > 0.9 * full_rpm)
    down, _ = ramp(s, 0.10, lambda r: r < 0.5 * full_rpm)
    return (f"idle {idle_rpm:.0f} rpm -> 90 % of {full_rpm:.0f} rpm in {up:.2f} s "
            f"(peak {peak_up:.0f} A, ESC limited); chop -> 50 % rpm in {down:.2f} s "
            f"(coasts down, no regen braking)")


# --- Flap checks (wingflight_stol_1m6) --------------------------------------

FLAP_SETTINGS = (0.0, 0.5, 1.0)  # up / take-off / landing, i.e. 0, 20, 40 deg
FULL_FLAP_DEG = 40.0
FLAP_TRAVEL_S = 2.5  # the model's 0.5/s rate limit (2 s full travel) plus margin


def _tunnel_coeffs(v, flap, alpha, settle=FLAP_TRAVEL_S):
    """(CL, CD, Cm, flap position in deg) on the rig, engine idle.

    The settle has to outlast the flap's own travel, and the assertion is the
    point of this helper: at 1.5 s a commanded 40 deg has only reached 30, and
    every coefficient quoted for "40 deg" is then a coefficient for 30 deg.
    Nothing about the reading says so, which is why it is checked rather than
    trusted.
    """
    f = tunnel(v, 0.0, settle=settle, alpha_deg=alpha, flap=flap)
    pos = f["fcs/flap-pos-deg"]
    if abs(pos - flap * FULL_FLAP_DEG) > 0.5:
        raise AssertionError(
            f"flap still travelling after {settle:.1f} s: commanded "
            f"{flap * FULL_FLAP_DEG:.0f} deg, reached {pos:.1f} deg")
    qS = f["aero/qbar-psf"] * f["metrics/Sw-sqft"]
    return (abs(f["forces/fwz-aero-lbs"]) / qS,
            abs(f["forces/fwx-aero-lbs"]) / qS,
            f["moments/m-aero-lbsft"] / (qS * f["metrics/cbarw-ft"]),
            pos)


def check_flap_polar():
    """What the flaps buy and what they cost, at the alpha you cruise at."""
    out = []
    base = None
    for flap in FLAP_SETTINGS:
        cl, cd, cm, pos = _tunnel_coeffs(15.0, flap, 4.0)
        if base is None:
            base = (cl, cd, cm)
        out.append(f"{pos:.0f} deg: CL {cl:.2f} (+{cl - base[0]:.2f}), "
                   f"CD {cd:.3f} (+{cd - base[1]:.3f}), L/D {cl / cd:.1f}, "
                   f"Cm {cm:+.4f} ({cm - base[2]:+.4f})")
    return "15 m/s, alpha 4 deg, idle:\n   " + "\n   ".join(out)


def check_flap_stall():
    """The number that justifies the whole configuration: how much slower it
    can be flown. Measured with a windmilling prop, i.e. an idle approach."""
    out = []
    clean = None
    for flap in FLAP_SETTINGS:
        best, best_a = 0.0, 0
        for a in range(6, 22):
            cl, _, _, _ = _tunnel_coeffs(15.0, flap, float(a))
            if cl > best:
                best, best_a = cl, a
        w = 2.8 * 9.80665
        v = math.sqrt(2 * w / (1.225 * 0.48 * best))
        if clean is None:
            clean = v
        out.append(f"{flap * FULL_FLAP_DEG:.0f} deg: CLmax {best:.2f} at alpha {best_a} deg, "
                   f"stall {v:.2f} m/s ({100 * (v / clean - 1):+.0f} %)")
    return "idle, windmilling prop:\n   " + "\n   ".join(out)


def check_flap_travel():
    """Deployment is slow on purpose - a step input here is a step input to the
    pitch loop. The FC slews its own rule as well; whichever is slower wins."""
    s = Sim(airspeed_mps=15.0, trim=True)
    marks = []
    for target in (1.0, 0.0):
        s.controls(flap=target)
        t0 = s.t
        reached = [None]

        def watch(sim):
            if reached[0] is None and abs(sim["fcs/flap-actuator"] - target) < 1e-3:
                reached[0] = sim.t - t0
        s.run(5.0, watch)
        marks.append(f"{'deploy' if target else 'retract'} {reached[0]:.2f} s"
                     if reached[0] is not None else "not within 5 s")
    return "full travel: " + ", ".join(marks)


def check_short_field():
    """The payoff: ground roll to lift-off, clean against the flap settings.

    Two things this has to get right, both learned the hard way:

    Flaps are set BEFORE the throttle goes up, which is also how it is done for
    real. Commanding them at brake release instead measures a configuration the
    aircraft never had: the 0.5/s rate limit means 40 deg has only reached
    about 22 deg by the time a 5 m ground roll is over, so 20 and 40 deg come
    out identical - not because the extra flap does nothing, but because it is
    still travelling.

    Elevator stays neutral. Holding it back does not produce a three-point
    lift-off here; it pitches the airframe past 50 deg on the gear, alpha goes
    past 90, and it falls back onto the runway about two seconds in. An
    h-agl trigger fires during that rotation and reports a "ground roll" for a
    take-off that never happened. Neutral is what actually flies, and what the
    STOL numbers below are measured at.

    Clean genuinely will not leave the ground inside the window at neutral
    elevator, which is a result: at this deck angle the wing needs the flap.
    """
    out = []
    clean = None
    for flap in FLAP_SETTINGS:
        s = Sim(start="ground")
        s.controls(thr=0.0, flap=flap, ele=0.0)
        s.run(FLAP_TRAVEL_S)  # flaps out and settled before the roll starts
        deployed = s["fcs/flap-pos-deg"]
        start_m = s["position/distance-from-start-mag-mt"]
        s.controls(thr=1.0)
        lift_off = [None]

        def watch(sim):
            if lift_off[0] is None and sim["position/h-agl-ft"] * 0.3048 > 0.45:
                lift_off[0] = (sim["position/distance-from-start-mag-mt"] - start_m,
                               sim["velocities/vg-fps"] * 0.3048)
        s.run(12.0, watch)
        if lift_off[0] is None:
            out.append(f"{deployed:.0f} deg: no lift-off in 12 s")
            continue
        d, v = lift_off[0]
        # Only the clean run is a baseline. If it never left the ground there is
        # nothing to be a percentage of, so none are quoted - rather than the
        # 20 deg run silently becoming the 0 % reference.
        if flap == FLAP_SETTINGS[0]:
            clean = d
        against = f" ({100 * (d / clean - 1):+.0f} %)" if clean else ""
        out.append(f"{deployed:.0f} deg: airborne in {d:.1f} m at {v:.1f} m/s{against}")
    return "flaps set first, then full throttle, elevator neutral:\n   " + "\n   ".join(out)


def check_glide():
    """Approach angle clean against full flap, engine idle."""
    out = []
    for flap in (0.0, 1.0):
        s = Sim(airspeed_mps=13.0, trim=True)
        s.controls(thr=0.0, flap=flap)
        s.run(3.0)
        h0, t0 = s["position/h-sl-ft"] * 0.3048, s.t
        s.run(6.0)
        dh = h0 - s["position/h-sl-ft"] * 0.3048
        dist = max(0.1, s["velocities/vg-fps"] * 0.3048 * (s.t - t0))
        out.append(f"{flap * 40:.0f} deg: {dh / (s.t - t0):.1f} m/s down at "
                   f"{s['velocities/vt-fps'] * 0.3048:.1f} m/s, glide {dist / max(0.01, dh):.1f}:1")
    return "idle from 13 m/s trim:\n   " + "\n   ".join(out)


def check_departure():
    """A jet wing with no prop wash has nothing left to fly on once it stalls."""
    s = Sim(airspeed_mps=30.0, trim=True)
    s.controls(thr=0.15)
    ele0 = s["fcs/elevator-cmd-norm"]
    worst = {"bank": 0.0, "alpha": 0.0}

    def ramp(s):
        s.controls(ele=max(-1.0, ele0 - (s.t / 5.0) * (ele0 + 1.0)))
        worst["bank"] = max(worst["bank"], abs(s["attitude/phi-deg"]))
        worst["alpha"] = max(worst["alpha"], s["aero/alpha-deg"])
    s.run(6.0, ramp)
    return (f"15 % throttle, elevator ramped to full up over 5 s: peak alpha {worst['alpha']:.0f} deg, "
            f"max bank {worst['bank']:.0f} deg, ends at {s['velocities/vt-fps'] * 0.3048:.0f} m/s")


# --- 4D checks (wingflight_4d_shock) ----------------------------------------
#
# The model's ESC latches a spin direction and only reverses the prop once it
# has braked to a stop, so "thrust" below is always the signed thrust along the
# body X axis - what the gimbal and the airframe actually feel - and the
# throttle is the FC's signed -1..1 motor command.
#
# The firmware estimates both reversals with first-order lags of the motor
# command (flight/reverse_flight.c): the thrust with reverse_motor_time (80 ms
# by default) - the gimbal flips when that estimate crosses zero - and the
# speed with reverse_time_constant (400 ms), normalised so the steady speed
# equals the command - the surfaces flip when that one does. A first-order
# lag stepped from a to b crosses zero after tau * ln((a - b) / -b), so each
# measured crossing below also says which constant would have put the flip
# exactly there.

FW_MOTOR_TAU_S = 0.080   # reverse_motor_time default
FW_SPEED_TAU_S = 0.400   # reverse_time_constant default


def signed_thrust_n(s):
    return s["propulsion/engine/thrust-lbs"] * s["fcs/esc-dir"] * 4.4482


def lag_zero_crossing(a, b, tau):
    """When a first-order lag stepped from a to b (opposite signs) crosses 0."""
    return tau * math.log((a - b) / -b)


def fit_tau(t, a, b):
    """The time constant whose zero crossing for a step a -> b lands at t."""
    return t / math.log((a - b) / -b)


def hover_throttle(direction):
    """Signed throttle that holds a vertical hover: nose up on forward thrust,
    nose down on reverse thrust. Bisected on the vertical acceleration of a
    fresh hover, held still for a second first so the prop is at speed."""
    lo, hi = 0.2, 1.0
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        s = Sim(airspeed_mps=0.0, theta_deg=90.0 * direction)
        s.fdm["forces/hold-down"] = 1
        s.controls(thr=direction * mid)
        s.run(1.0)
        s.fdm["forces/hold-down"] = 0
        s.run(0.25)
        climbing = -s["velocities/v-down-fps"] > 0.0
        lo, hi = (lo, mid) if climbing else (mid, hi)
    return direction * 0.5 * (lo + hi)


def check_static_reverse():
    s = tunnel(0.0, -1.0, settle=3.0)
    return (f"full reverse: thrust {signed_thrust_n(s) / 9.80665:+.2f} kg, "
            f"{s['fcs/prop-rpm-signed']:+.0f} rpm, {s['propulsion/engine/current-amperes']:.0f} A "
            f"(full forward is the 'static' check)")


def check_reversal():
    """Held at zero airspeed: how long the ESC takes to turn the prop round,
    against when the firmware flips the gimbal."""
    out = []
    for a, b in ((1.0, -1.0), (-1.0, 1.0), (0.5, -0.5), (0.5, -1.0)):
        final = signed_thrust_n(tunnel(0.0, b, settle=3.0))
        s = tunnel(0.0, a, settle=3.0)
        s.controls(thr=b)
        t0 = s.t
        marks = {"flip": None, "zero": None, "90": None}

        def watch(sim):
            t = sim.t - t0
            thrust = signed_thrust_n(sim)
            if marks["flip"] is None and sim["fcs/esc-dir"] * b > 0:
                marks["flip"] = t
            if marks["zero"] is None and thrust * b > 0:
                marks["zero"] = t
            if marks["90"] is None and thrust / final > 0.9:
                marks["90"] = t
        rig_run(s, 1.5, watch)
        fw = lag_zero_crossing(a, b, FW_MOTOR_TAU_S)
        out.append(f"{a:+.1f} -> {b:+.1f}: thrust through zero after {marks['zero'] * 1000:.0f} ms "
                   f"(prop stopped and reversed), 90 % of {final:+.1f} N after {marks['90'] * 1000:.0f} ms; "
                   f"firmware flips the gimbal after {fw * 1000:.0f} ms -> reverse_motor_time "
                   f"{fit_tau(marks['zero'], a, b) * 1000:.0f} ms would match")
    return "held, zero airspeed:\n   " + "\n   ".join(out)


def check_coast():
    """Motor command 0 (the FC's deadband): the ESC stops driving and the prop
    windmills down on its own drag. The firmware's thrust estimate decays with
    reverse_motor_time and fades the gimbal out below reverse_fade (15 %)."""
    s = tunnel(0.0, 1.0, settle=3.0)
    t0_thrust = signed_thrust_n(s)
    s.controls(thr=0.0)
    t0 = s.t
    marks = {}

    def watch(sim):
        frac = signed_thrust_n(sim) / t0_thrust
        for level in (0.5, 0.15, 0.05):
            if level not in marks and frac < level:
                marks[level] = sim.t - t0
    rig_run(s, 4.0, watch)
    txt = ", ".join(f"{int(level * 100)} % after {marks[level]:.2f} s" if level in marks
                    else f"{int(level * 100)} % not within 4 s" for level in (0.5, 0.15, 0.05))
    fw15 = FW_MOTOR_TAU_S * math.log(1 / 0.15)
    return (f"full forward -> 0, held: thrust falls to {txt}; the firmware's estimate is at 15 % "
            f"(gimbal faded out) after {fw15:.2f} s")


def check_hover_4d():
    out = []
    for direction, pose in ((1, "nose up, forward thrust"), (-1, "nose down, reverse thrust")):
        thr = hover_throttle(direction)
        s = Sim(airspeed_mps=0.0, theta_deg=90.0 * direction)
        s.fdm["forces/hold-down"] = 1
        s.controls(thr=thr)
        s.run(1.0)
        s.fdm["forces/hold-down"] = 0
        s.run(2.0)
        out.append(f"{pose}: throttle {thr:+.2f}, {s['propulsion/engine/current-amperes']:.1f} A; hands off 2 s: "
                   f"roll {deg(s['velocities/p-rad_sec']):+.0f} deg/s, pitch {s['attitude/theta-deg']:+.0f} deg, "
                   f"climb {-s['velocities/v-down-fps'] * 0.3048:+.1f} m/s")
    return "\n   ".join(out)


def check_gimbal_signs():
    """Forward, the gimbal must push the same way as the surface beside it (the
    mixer uses the same weights, like the jet's nozzle). Reversed, the same
    tilt must push the OTHER way - that is the flip the firmware's vector
    factor makes."""
    thr = abs(hover_throttle(1))
    _, m_fwd, _ = tunnel_moments(0.0, thr, tvp=1.0)
    _, _, n_fwd = tunnel_moments(0.0, thr, tvy=1.0)
    _, m_ele, _ = tunnel_moments(0.0, thr, ele=1.0)
    _, _, n_rud = tunnel_moments(0.0, thr, rud=1.0)
    _, m_rev, _ = tunnel_moments(0.0, -thr, tvp=1.0)
    _, _, n_rev = tunnel_moments(0.0, -thr, tvy=1.0)
    ok = m_fwd < 0 and n_fwd < 0 and m_ele < 0 and n_rud < 0 and m_rev > 0 and n_rev > 0
    return (f"+1 at hover thrust ({thr:.2f}), zero airspeed: forward - gimbal pitch {m_fwd:+.3f} / elevator "
            f"{m_ele:+.3f} Nm (nose down), gimbal yaw {n_fwd:+.3f} / rudder {n_rud:+.3f} Nm (nose left); "
            f"reversed - gimbal pitch {m_rev:+.3f}, yaw {n_rev:+.3f} Nm (flipped) "
            f"-> {'AGREE' if ok else 'MISMATCH'}")


def check_gimbal_authority():
    """Which control has the authority where: in the hover the slipstream keeps
    the surfaces alive forward but not reversed, and the gimbal is the same
    either way round. In flight the surfaces take over."""
    out = []
    for v in (0.0, 5.0, 10.0):
        for direction in (1, -1):
            thr = 0.6 * direction
            tf = direction < 0 and v > 0
            _, m_ele, _ = tunnel_moments(v, thr, tail_first=tf, ele=1.0)
            _, m_gim, _ = tunnel_moments(v, thr, tail_first=tf, tvp=1.0)
            l_ail, _, _ = tunnel_moments(v, thr, tail_first=tf, ail=1.0)
            way = "forward" if direction > 0 else ("reversed" if v == 0 else "tail-first")
            out.append(f"{v:.0f} m/s {way}, throttle {thr:+.1f}: pitch elevator {m_ele:+.3f} / gimbal "
                       f"{m_gim:+.3f} Nm, roll aileron {l_ail:+.3f} Nm")
    return "full deflection:\n   " + "\n   ".join(out)


def check_tail_first():
    """Flying backwards, every control works the other way round - the surfaces
    because the air comes from behind, the gimbal because the thrust does.
    That is what the firmware's surface and vector factors of -1 undo."""
    v, thr = 6.0, -0.6
    l_ail, _, _ = tunnel_moments(v, thr, tail_first=True, ail=1.0)
    _, m_ele, _ = tunnel_moments(v, thr, tail_first=True, ele=1.0)
    _, _, n_rud = tunnel_moments(v, thr, tail_first=True, rud=1.0)
    _, m_gim, _ = tunnel_moments(v, thr, tail_first=True, tvp=1.0)
    _, _, n_gim = tunnel_moments(v, thr, tail_first=True, tvy=1.0)
    ok = l_ail < 0 and m_ele > 0 and n_rud > 0 and m_gim > 0 and n_gim > 0
    return (f"+1 at {v:.0f} m/s tail-first, throttle {thr:+.1f}: aileron {l_ail:+.3f} (roll left), "
            f"elevator {m_ele:+.3f} (nose up), rudder {n_rud:+.3f} (nose right), gimbal pitch {m_gim:+.3f}, "
            f"yaw {n_gim:+.3f} Nm -> {'ALL REVERSED' if ok else 'NOT ALL REVERSED'}")


def check_reversal_flight():
    """In free flight from trimmed level cruise, full reverse with the controls
    neutral: when the thrust and then the airspeed really cross zero, against
    the firmware's estimates. Short on purpose - with nothing flying it, the
    aircraft departs once it is going backwards."""
    out = []
    for v in (8.0, 12.0):
        s = Sim(airspeed_mps=v, trim=True)
        a = s.throttle
        s.controls(thr=-1.0)
        t0 = s.t
        marks = {"thrust": None, "u": None}

        def watch(sim):
            t = sim.t - t0
            if marks["thrust"] is None and signed_thrust_n(sim) < 0:
                marks["thrust"] = t
            if marks["u"] is None and sim["velocities/u-aero-fps"] < 0:
                marks["u"] = t
        s.run(3.0, watch)
        fw_t = lag_zero_crossing(a, -1.0, FW_MOTOR_TAU_S)
        fw_u = lag_zero_crossing(a, -1.0, FW_SPEED_TAU_S)
        u_txt = (f"airspeed through zero after {marks['u'] * 1000:.0f} ms (firmware: {fw_u * 1000:.0f} ms -> "
                 f"reverse_time_constant {fit_tau(marks['u'], a, -1.0) * 1000:.0f} ms would match)"
                 if marks["u"] is not None else "airspeed not through zero within 3 s")
        out.append(f"{v:.0f} m/s, trim throttle {a:.2f} -> -1: thrust through zero after "
                   f"{marks['thrust'] * 1000:.0f} ms (firmware: {fw_t * 1000:.0f} ms), {u_txt}")
    return "\n   ".join(out)


# --- Flight-log checks (wingflight_trainer_1m1) -----------------------------
#
# This model was identified from flight logs, so it can be held to them. Every
# target is at 15 m/s, 86 % throttle, sea level, controls per 500 us of servo:
# angular accelerations in rad/s2, ay and az in m/s2, per rad, rad/s or unit
# command. Where they come from: models/docs/trainer-model.md.

LOG_DERIVATIVES = {
    # name: (what is varied, step, which acceleration, target from the logs)
    "ay_beta": ("beta", 0.035, "ay", -32.8), "az_alpha": ("alpha", 0.017, "az", -220.0),
    "l_beta": ("beta", 0.035, "l", -146.0), "l_p": ("p", 0.3, "l", -27.9), "l_r": ("r", 0.3, "l", 4.5),
    "l_aileron": ("ail", 0.3, "l", 149.0),
    "m_alpha": ("alpha", 0.017, "m", -50.0), "m_q": ("q", 0.3, "m", -20.6), "m_elevator": ("ele", 1.0, "m", -74.8),
    "n_beta": ("beta", 0.035, "n", 53.0), "n_p": ("p", 0.3, "n", -0.81), "n_r": ("r", 0.3, "n", -6.2),
    "n_rudder": ("rud", 0.3, "n", -23.5),
}
# Forward specific force (thrust minus drag, plus lift's forward part) in level
# flight, m/s2, as the accelerometer logged it: {throttle: {airspeed: a}}.
LOG_FORWARD_ACCEL = {
    0.58: {13: 0.62, 16: -0.64}, 0.78: {10: 2.50, 13: 1.47, 16: 0.63, 19: -0.34},
    0.92: {10: 3.28, 13: 2.19, 16: 1.26, 19: 0.36}, 1.0: {10: 3.71, 13: 3.07, 16: 1.57, 19: 0.45},
}


def aero_state(airspeed_mps, throttle, alpha=0.0, beta=0.0, p=0.0, q=0.0, r=0.0, pack_v=None, **ctrl):
    """Body accelerations with the aircraft pinned at exactly this flight state
    (rad, rad/s) while the prop and servos settle, near sea level."""
    s = Sim(airspeed_mps=airspeed_mps, altitude_ft=100.0)
    f = s.fdm
    s.controls(**ctrl)
    cells = jb.profile(AIRCRAFT, "cells")
    f["fcs/throttle-cmd-norm"] = throttle * (pack_v / (4.2 * cells) if pack_v else 1.0)
    f["ic/theta-deg"] = deg(alpha)
    v = airspeed_mps * FPS_PER_MPS
    for _ in range(20):
        f["ic/u-fps"] = v * math.cos(alpha) * math.cos(beta)
        f["ic/v-fps"] = v * math.sin(beta)
        f["ic/w-fps"] = v * math.sin(alpha) * math.cos(beta)
        f["ic/p-rad_sec"], f["ic/q-rad_sec"], f["ic/r-rad_sec"] = p, q, r
        f.run_ic()
        for _ in range(24):
            f.run()
    f.run_ic()
    mass, inertia = s["inertia/mass-slugs"], {"l": "ixx", "m": "iyy", "n": "izz"}
    out = {k: s[f"moments/{k}-aero-lbsft"] / s[f"inertia/{i}-slugs_ft2"] for k, i in inertia.items()}
    out.update({f"a{k}": s[f"forces/fb{k}-aero-lbs"] / mass / FPS_PER_MPS for k in "xyz"})
    out["ax"] += s["propulsion/engine/thrust-lbs"] / mass / FPS_PER_MPS
    return out


def check_log_derivatives(tolerance=0.10):
    base_alpha = math.radians(2.5)
    base = aero_state(15.0, 0.86, alpha=base_alpha)
    out, bad = [], []
    for name, (what, step, axis, target) in LOG_DERIVATIVES.items():
        state = {"alpha": base_alpha, what: step + (base_alpha if what == "alpha" else 0.0)}
        got = (aero_state(15.0, 0.86, **state)[axis] - base[axis]) / step
        out.append(f"{name} {got:.3g} ({target:g})")
        if abs(got / target - 1.0) > tolerance:
            bad.append(name)
    return (", ".join(out) + f"\n   model (logs), within {tolerance:.0%} -> "
            + ("ALL AGREE" if not bad else f"MISMATCH: {', '.join(bad)}"))


def check_log_forward_accel(tolerance=0.5):
    out, worst = [], 0.0
    for thr, row in LOG_FORWARD_ACCEL.items():
        cells = []
        for v, target in row.items():
            # Level flight: find the alpha whose normal force carries the weight.
            alpha = 0.0
            for _ in range(4):
                a = aero_state(v, thr, alpha=alpha, pack_v=11.7)
                b = aero_state(v, thr, alpha=alpha + 0.01, pack_v=11.7)
                alpha += (-9.81 - a["az"]) / (b["az"] - a["az"]) * 0.01
            got = aero_state(v, thr, alpha=alpha, pack_v=11.7)["ax"]
            worst = max(worst, abs(got - target))
            cells.append(f"{v} m/s {got:+.2f} ({target:+.2f})")
        out.append(f"throttle {thr:.2f}: " + ", ".join(cells))
    return ("m/s2, model (logs)\n   " + "\n   ".join(out)
            + f"\n   worst {worst:.2f} m/s2 -> {'AGREE' if worst <= tolerance else 'MISMATCH'}")


# Checks every model runs, then the ones that only mean something for one of
# them. An aircraft with no entry gets the common set.
COMMON_CHECKS = {
    "static": check_static,
    "roll": check_roll_rate,
    "taxi": check_taxi,
    "takeoff": check_takeoff_swing,
    "endurance": check_endurance,
    "wind": lambda: "\n   ".join(check_wind(w) for w in ("off", "light", "moderate", "strong")),
}
AIRCRAFT_CHECKS = {
    "wingflight_3d_2m": {
        "trim": lambda: "\n   ".join(check_trim(v) for v in (12, 20, 30)),
        "snap": check_snap,
        "snap-rudder": check_snap_no_aileron,
        "spin": check_spin,
        "spin-power": lambda: check_spin(0.55),
        "stall": check_stall,
        "hover": check_hover,
    },
    "wingflight_stol_1m6": {
        "trim": lambda: "\n   ".join(check_trim(v) for v in (12, 15, 20)),
        "endurance": lambda: check_endurance(15.0),
        "flap-polar": check_flap_polar,
        "flap-stall": check_flap_stall,
        "flap-travel": check_flap_travel,
        "short-field": check_short_field,
        "glide": check_glide,
        "stall": check_stall,
    },
    "wingflight_trainer_1m1": {
        "log-derivatives": check_log_derivatives,
        "log-forward-accel": check_log_forward_accel,
        "trim": lambda: "\n   ".join(check_trim(v) for v in (11, 15, 19)),
        "roll": lambda: check_roll_rate((11, 15, 19)),
        "endurance": lambda: check_endurance(15.0),
        "wind": lambda: "\n   ".join(check_wind(w, 15.0, 2.5) for w in ("off", "light", "moderate", "strong")),
        "stall": check_stall,
        "spin": check_spin,
    },
    "wingflight_edf_jet": {
        "trim": lambda: "\n   ".join(check_trim(v) for v in (20, 35, 50)),
        # At its real cruise, not the 3D model's 20 m/s - a jet loitering at
        # 20 m/s flatters the pack by more than a factor of two.
        "endurance": lambda: check_endurance(35.0),
        "spool": check_spool,
        "tvc-signs": check_tvc_signs,
        "tvc-authority": check_tvc_authority,
        "tvc-throttle": check_tvc_throttle,
        "surfaces-at-rest": check_surfaces_at_rest,
        "departure": check_departure,
    },
    "wingflight_4d_shock": {
        "trim": lambda: "\n   ".join(check_trim(v) for v in (6, 10, 14)),
        "roll": lambda: check_roll_rate((6, 10, 14)),
        "endurance": lambda: check_endurance(10.0),
        # At its cruise, not the 3D model's 20 m/s, which is past its top speed.
        "wind": lambda: "\n   ".join(check_wind(w, 10.0, 3.8) for w in ("off", "light", "moderate", "strong")),
        "static-reverse": check_static_reverse,
        "reversal": check_reversal,
        "coast": check_coast,
        "hover": check_hover_4d,
        "gimbal-signs": check_gimbal_signs,
        "gimbal-authority": check_gimbal_authority,
        "tail-first": check_tail_first,
        "reversal-flight": check_reversal_flight,
        "spin": check_spin,
    },
}


def checks_for(aircraft):
    merged = dict(COMMON_CHECKS)
    merged.update(AIRCRAFT_CHECKS.get(aircraft, {}))
    merged.setdefault("trim", lambda: "\n   ".join(check_trim(v) for v in (12, 20, 30)))
    return merged


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--aircraft", default=jb.DEFAULT_AIRCRAFT,
                        help=f"JSBSim model to check (default: {jb.DEFAULT_AIRCRAFT}; the repo's other models "
                             "are wingflight_edf_jet, wingflight_stol_1m6, wingflight_4d_shock and "
                             "wingflight_trainer_1m1)")
    parser.add_argument("--no-battery", action="store_true", help="Run without the battery model")
    parser.add_argument("--only", nargs="*", help="Run only these checks")
    args = parser.parse_args()
    global BATTERY, AIRCRAFT
    BATTERY = not args.no_battery
    AIRCRAFT = args.aircraft
    checks = checks_for(AIRCRAFT)
    unknown = [n for n in (args.only or ()) if n not in checks]
    if unknown:
        parser.error(f"unknown check(s) for {AIRCRAFT}: {', '.join(unknown)}; "
                     f"available: {', '.join(sorted(checks))}")
    width = max(len(n) for n in (args.only or checks))
    for name in args.only or checks:
        print(f"{name:>{width}}: {checks[name]()}", flush=True)


if __name__ == "__main__":
    main()
