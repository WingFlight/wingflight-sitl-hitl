#!/usr/bin/env python
"""Closed-loop 4D check: the real firmware flies the 4D shockflyer model
through a reversal and back.

The firmware's own SITL check (wingflight-firmware src/test/sitl/
reverse_flight_sitl.py) drives the reverse-flight logic with a scripted gyro,
so it proves the logic but not that the result flies. This one closes the
loop: SITL (built from firmware with bidirectional throttle) runs against the JSBSim model
wingflight_4d_shock, and a scripted pilot flies it the way a person would -
wings level, height and heading held with the sticks, in rate mode - while the
throttle goes from forward to full reverse and back.

What it does, start to finish:
  1. Starts SITL in its own run directory (work/run_4d, so your normal
     work/run/eeprom.bin is left alone) from a fresh eeprom.bin.
  2. Applies models/presets/shockflyer_4d.txt over MSP (sitl/apply_preset.py),
     which saves and makes SITL exit, and starts SITL again.
  3. Runs the model in this process at 120 Hz - the bridge's own actuator,
     battery and sensor code, so the FC sees exactly what it sees under
     sitl/jsbsim_bridge.py - and streams RC over MSP on 5761.
  4. Flies: arm at mid stick on the ground, full forward take-off, climb to
     20 m, cruise, full reverse until the aircraft has stopped and flown
     backwards for a while, then forward again.

Checks (PASS/FAIL lines, summary at the end, exit code 1 on any FAIL):
  - the FC arms at mid stick with an ARM switch, and latches airborne
  - forward cruise: state forward, gimbal and surface factors +1
  - after the reversal: the FC passes through handover to reverse, the model
    really flies tail-first (airspeed along body X negative), and the
    attitude stays under control (no departure, no ground contact)
  - back to forward the same way round
It also prints the timing of the reversal as the FC estimated it next to what
the model did - when the thrust and the motion really changed sign - which is
what reverse_motor_time and reverse_time_constant are meant to match.

Usage:
    work\\venv\\Scripts\\python.exe tests\\sitl_4d_flight.py
    work\\venv\\Scripts\\python.exe tests\\sitl_4d_flight.py --sitl C:\\path\\to\\wingflight_SITL.elf
    work\\venv\\Scripts\\python.exe tests\\sitl_4d_flight.py --csv work\\logs\\4d_flight.csv

The SITL binary defaults to $WINGFLIGHT_FIRMWARE_DIR\\obj\\main\\wingflight_SITL.elf,
else work\\wingflight-firmware\\obj\\main\\wingflight_SITL.elf (sitl\\common.ps1).
"""
import argparse
import math
import os
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "sitl"))
import jsbsim_bridge as jb  # noqa: E402

HOST = "127.0.0.1"
RC_PORT, MSP_PORT = 5761, 5763
AIRCRAFT = "wingflight_4d_shock"
PRESET = os.path.join(REPO, "models", "presets", "shockflyer_4d.txt")

MSP_STATUS, MSP_SET_RAW_RC, MSP_ACC_CAL = 101, 200, 205
MSP2_RF_STATUS = 0x5F44
FLAG_NAMES = ["NO_GYRO", "FAILSAFE", "RX_FAILSAFE", "BAD_RX_RECOVERY", "BOXFAILSAFE",
              "GOVERNOR", "RPM_SIGNAL", "THROTTLE", "ANGLE", "BOOT_GRACE_TIME",
              "NOPREARM", "LOAD", "CALIBRATING", "CLI", "NO_ARM_SWITCH", "BST", "MSP",
              "PARALYZE", "GPS", "RESC", "RPMFILTER", "REBOOT_REQUIRED",
              "DSHOT_BITBANG", "ACC_CALIBRATION", "MOTOR_PROTOCOL", "OVERRIDE",
              "RX_INPUT_BACKUP", "ARM_SWITCH"]
ARMING_DISABLED_ACC_CALIBRATION = 1 << 23
STATES = ["off", "disarmed", "ground", "motorStopped", "forward", "handover", "reverse"]

results = []


def check(name, ok, detail=""):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  -- {detail}" if detail else ""), flush=True)


def flags_str(f):
    return "|".join(n for i, n in enumerate(FLAG_NAMES) if f & (1 << i)) or "(none)"


# --- MSP ---------------------------------------------------------------------

def crc8_dvb_s2(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class Msp:
    def __init__(self, port, timeout=2.0):
        self.sock = socket.create_connection((HOST, port), timeout=timeout)
        self.buf = b""
        self.lock = threading.Lock()

    def send_v1(self, cmd, payload=b""):
        crc = len(payload) ^ cmd
        for b in payload:
            crc ^= b
        self.sock.sendall(b"$M<" + bytes([len(payload), cmd]) + payload + bytes([crc]))

    def send_v2(self, cmd, payload=b""):
        body = struct.pack("<BHH", 0, cmd, len(payload)) + payload
        self.sock.sendall(b"$X<" + body + bytes([crc8_dvb_s2(body)]))

    def _read(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("MSP socket closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def recv(self, want, timeout=1.0):
        end = time.time() + timeout
        while time.time() < end:
            while self._read(1) != b"$":
                pass
            kind = self._read(2)
            if kind[0:1] == b"M":
                size, cmd = self._read(2)
                payload = self._read(size)
                self._read(1)
            elif kind[0:1] == b"X":
                _, cmd, size = struct.unpack("<BHH", self._read(5))
                payload = self._read(size)
                self._read(1)
            else:
                continue
            if cmd == want:
                return None if kind[1:2] == b"!" else payload
        raise TimeoutError(f"no MSP reply for {want:#x}")

    def query(self, cmd, payload=b""):
        with self.lock:
            (self.send_v2 if cmd > 254 else self.send_v1)(cmd, payload)
            return self.recv(cmd)


def fc_status(msp):
    p = msp.query(MSP_STATUS)
    return bool(struct.unpack_from("<I", p, 6)[0] & 1), struct.unpack_from("<I", p, 17)[0]


def rf_status(msp):
    p = msp.query(MSP2_RF_STATUS)
    _, enabled, state, direction, _, _ = struct.unpack_from("<BBBbBH", p, 0)
    vals = [v / 1000 for v in struct.unpack_from("<6h", p, 7)]
    return dict(enabled=enabled, state=STATES[state] if state < len(STATES) else str(state), dir=direction,
                stick=vals[0], motor=vals[1], thrust=vals[2], speed=vals[3], vec=vals[4], surf=vals[5])


# --- SITL --------------------------------------------------------------------

def default_sitl():
    fw = os.environ.get("WINGFLIGHT_FIRMWARE_DIR") or os.path.join(REPO, "work", "wingflight-firmware")
    return os.path.join(fw, "obj", "main", "wingflight_SITL.elf")


def start_sitl(exe, run_dir, tag):
    out = open(os.path.join(run_dir, f"sitl_{tag}.log"), "w")
    return subprocess.Popen([exe], cwd=run_dir, stdout=out, stderr=subprocess.STDOUT,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))


def wait_port(port, seconds):
    end = time.time() + seconds
    while time.time() < end:
        try:
            socket.create_connection((HOST, port), timeout=0.5).close()
            return True
        except OSError:
            time.sleep(0.2)
    return False


def stop(proc, seconds=5.0):
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.wait(seconds)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(2)


def prepare_sitl(exe, run_dir, preset, extra=()):
    """Fresh eeprom.bin, then the 4D preset plus any extra CLI lines (applied
    before its final save). Returns the running SITL."""
    os.makedirs(run_dir, exist_ok=True)
    if extra:
        lines = [l for l in open(preset, encoding="utf-8").read().splitlines() if l.strip() != "save"]
        preset_path = os.path.join(run_dir, "preset_4d.txt")
        with open(preset_path, "w", encoding="utf-8") as f:
            f.write("\n".join(lines + list(extra) + ["save"]) + "\n")
        print(f"[4d] extra settings: {'; '.join(extra)}")
        preset = preset_path
    for name in ("eeprom.bin", "blackbox_flash.bin"):
        path = os.path.join(run_dir, name)
        if os.path.exists(path):
            os.remove(path)
    print(f"[4d] fresh eeprom.bin in {run_dir}")
    p = start_sitl(exe, run_dir, "firstboot")
    stop(p, 20.0)
    if not os.path.exists(os.path.join(run_dir, "eeprom.bin")):
        sys.exit(f"SITL did not create eeprom.bin - see {run_dir}\\sitl_firstboot.log")

    print(f"[4d] applying {os.path.relpath(preset, REPO)}")
    p = start_sitl(exe, run_dir, "preset")
    if not wait_port(MSP_PORT, 10):
        stop(p, 0)
        sys.exit("SITL did not open its MSP port 5763")
    time.sleep(1.0)
    rc = subprocess.call([sys.executable, os.path.join(REPO, "sitl", "apply_preset.py"), "--quiet",
                          "--port", str(MSP_PORT), preset])
    stop(p, 5.0)
    if rc != 0:
        sys.exit("The preset was not applied cleanly - is this SITL built from firmware with 4D "
                 "(throttle_mode, reverse_* settings)?")

    p = start_sitl(exe, run_dir, "flight")
    if not (wait_port(RC_PORT, 10) and wait_port(MSP_PORT, 10)):
        stop(p, 0)
        sys.exit("SITL did not open its MSP ports after the preset")
    return p


# --- Pilot -------------------------------------------------------------------

def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def throttle_us(t):
    """Signed thrust -1..1 to the stick position the FC maps back to it:
    40 us deadband, then linear to the end of the 500 us half range."""
    if t == 0:
        return 1500
    return int(round(1500 + math.copysign(40 + 460 * min(1.0, abs(t)), t)))


class Pilot:
    """Rate mode, the way a person flies it: the sticks hold wings level, a
    height and a heading from what the aircraft is doing. Nothing here knows
    about reversal except one thing a pilot also knows: flying tail-first, the
    nose goes DOWN to climb, because the wing meets the air from behind."""

    def __init__(self):
        self.mode = "idle"
        self.thrust = 0.0
        self.h_ref = 20.0
        self.psi_ref = None
        self.pitch_hold = 0.0
        self.rc = [1500] * 18
        self.rc[4:8] = [1000, 1000, 1000, 1000]

    def update(self, fdm, h_agl_m):
        phi = fdm.get_property_value("attitude/phi-deg")
        theta = fdm.get_property_value("attitude/theta-deg")
        psi = fdm.get_property_value("attitude/psi-deg")
        u = fdm.get_property_value("velocities/u-aero-fps") * jb.FT_TO_M
        climb = -fdm.get_property_value("velocities/v-down-fps") * jb.FT_TO_M
        if self.psi_ref is None:
            self.psi_ref = psi

        # Stick commands, + = roll right / nose up / nose right. On the wire a
        # transmitter sends roll right and right rudder above 1500 us, but
        # pulling the stick back (nose up) BELOW 1500 us.
        roll = pitch = yaw = 0.0
        heading_err = wrap180(self.psi_ref - psi)
        if self.mode == "ground":
            yaw = clamp(0.03 * heading_err, -0.5, 0.5)
        elif self.mode == "rotate":
            pitch = 0.35                                      # deliberate: latches "airborne"
            yaw = clamp(0.03 * heading_err, -0.5, 0.5)
        elif self.mode in ("fly",):
            # Height -> pitch attitude, signed by which way the air comes from.
            way = 1.0 if u >= -0.5 else -1.0
            theta_ref = clamp(1.5 * (self.h_ref - h_agl_m) - 1.0 * climb, -20.0, 20.0) * way + self.pitch_hold
            pitch = clamp(0.025 * (theta_ref - theta), -0.6, 0.6)
            roll = clamp(0.02 * (0.0 - phi), -0.6, 0.6)
            yaw = clamp(0.02 * heading_err, -0.4, 0.4)
        self.rc[0] = int(1500 + 500 * roll)
        self.rc[1] = int(1500 - 500 * pitch)
        self.rc[2] = throttle_us(self.thrust)
        self.rc[3] = int(1500 + 500 * yaw)


# --- Flight ------------------------------------------------------------------

def run(args):
    sitl = prepare_sitl(args.sitl, args.run_dir, PRESET, [f"set {s}" for s in args.set])
    bargs = jb.parse_args(["--aircraft", AIRCRAFT, "--start", "ground", "--rate", "120"])
    fdm = jb.jsbsim.FGFDMExec(None)
    dt = 1.0 / bargs.rate
    fdm.set_dt(dt / bargs.substeps)        # before load_model, or rate limits run fast
    fdm.set_aircraft_path(jb.REPO_AIRCRAFT_DIR)
    fdm.load_model(AIRCRAFT)
    jb.apply_initial_conditions(fdm, bargs)
    h0_ft = fdm.get_property_value("position/h-sl-ft")
    ground_ft = bargs.terrain_elevation_ft

    recv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    recv.bind((HOST, bargs.recv_port))
    recv.setblocking(False)
    send = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    scale = jb.SurfaceScaler()
    actuators = jb.ActuatorState()
    environment = jb.Environment(fdm, bargs)
    imu = jb.ImuNoise(bargs.imu_noise, jb.profile(AIRCRAFT, "rpm_ref"))
    baro = jb.Barometer(bargs.baro_noise)

    pilot = Pilot()
    rc = Msp(RC_PORT)
    msp = Msp(MSP_PORT)
    stop_flag = threading.Event()
    latest = {"rf": None, "armed": False, "flags": 0}

    def rc_loop():
        while not stop_flag.is_set():
            try:
                rc.send_v1(MSP_SET_RAW_RC, struct.pack("<18H", *pilot.rc))
                rc.sock.setblocking(False)
                try:
                    while rc.sock.recv(4096):
                        pass
                except (BlockingIOError, OSError):
                    pass
                rc.sock.setblocking(True)
            except OSError:
                pass
            time.sleep(0.02)

    def status_loop():
        while not stop_flag.is_set():
            try:
                latest["armed"], latest["flags"] = fc_status(msp)
                latest["rf"] = rf_status(msp)
            except (OSError, TimeoutError, ConnectionError, struct.error):
                pass
            time.sleep(0.02)

    threading.Thread(target=rc_loop, daemon=True).start()
    threading.Thread(target=status_loop, daemon=True).start()

    csv = open(args.csv, "w") if args.csv else None
    if csv:
        csv.write("t,phase,state,fc_thrust,fc_speed,vec,surf,motor_cmd,esc_dir,prop_rpm,thrust_n,u_mps,"
                  "h_m,phi,theta,psi,p,q,r,s1,s2,s3,s4,s5\n")

    timeline = []          # (t, phase, rf state, u, signed thrust)
    phase = {"name": "wait-ready", "t0": 0.0}
    t = 0.0
    next_wall = time.monotonic()
    acc_cal_sent = False
    marks = {}

    def enter(name):
        phase["name"], phase["t0"] = name, t
        print(f"[4d] t={t:6.2f}s  {name}", flush=True)

    try:
        while True:
            jb.drain_actuator_updates(recv, actuators)
            environment.update(jb.apply_actuators(fdm, actuators, scale, bargs), dt)
            for _ in range(bargs.substeps):
                fdm.run()
            send.sendto(jb.build_baro_packet(fdm, baro, dt), (HOST, bargs.send_port))
            send.sendto(jb.build_fdm_packet(fdm, h0_ft, imu), (HOST, bargs.send_port))
            t += dt

            h = (fdm.get_property_value("position/h-sl-ft") - ground_ft) * jb.FT_TO_M
            u = fdm.get_property_value("velocities/u-aero-fps") * jb.FT_TO_M
            thrust_n = fdm.get_property_value("propulsion/engine/thrust-lbs") * fdm.get_property_value("fcs/esc-dir") * 4.4482
            rf = latest["rf"]
            state = rf["state"] if rf else "?"
            pilot.update(fdm, h)
            pt = t - phase["t0"]
            name = phase["name"]

            # ---- the flight plan ----
            if name == "wait-ready":
                pilot.mode, pilot.thrust = "ground", 0.0
                flags = latest["flags"]
                if flags & ARMING_DISABLED_ACC_CALIBRATION and not acc_cal_sent:
                    msp.query(MSP_ACC_CAL)
                    acc_cal_sent = True
                if pt > 3.0 and rf is not None and flags == 0:
                    check("arming flags clear at mid stick with an ARM switch", True)
                    pilot.rc[4] = 2000                       # AUX1 high: ARM (THRUST VECTOR is always on)
                    enter("arm")
                elif pt > 30.0:
                    check("arming flags clear at mid stick with an ARM switch", False, flags_str(flags))
                    break
            elif name == "arm":
                if latest["armed"]:
                    check("armed with the switch", True, f"state {state}")
                    enter("takeoff-roll")
                elif pt > 3.0:
                    check("armed with the switch", False, flags_str(latest["flags"]))
                    break
            elif name == "takeoff-roll":
                pilot.mode, pilot.thrust = "ground", 1.0
                if u > 7.0:
                    enter("rotate")
                elif pt > 8.0:
                    check("take-off roll reaches 7 m/s", False, f"u {u:.1f} m/s")
                    break
            elif name == "rotate":
                pilot.mode = "rotate"
                if pt > 0.6:
                    enter("climb")
            elif name == "climb":
                pilot.mode, pilot.thrust, pilot.h_ref = "fly", 0.8, 20.0
                if h > 17.0 and pt > 2.0:
                    check("airborne latched by the FC after the rotation", state not in ("ground", "?"), state)
                    enter("cruise")
                elif pt > 15.0:
                    check("climbs to 17 m", False, f"h {h:.1f} m")
                    break
            elif name == "cruise":
                pilot.mode, pilot.thrust = "fly", args.cruise
                if pt > 5.0:
                    ok = rf and rf["state"] == "forward" and rf["vec"] > 0.99 and rf["surf"] > 0.99
                    check("forward cruise: state forward, gimbal and surfaces +1", bool(ok), str(rf))
                    marks["cruise_u"] = u
                    enter("reverse")
            elif name == "reverse":
                pilot.mode, pilot.thrust = "fly", -args.reverse
                if "thrust0" not in marks and thrust_n < 0:
                    marks["thrust0"] = pt
                if "u0" not in marks and u < 0:
                    marks["u0"] = pt
                if "fc_vec" not in marks and rf and rf["vec"] < 0:
                    marks["fc_vec"] = pt
                if "fc_surf" not in marks and rf and rf["surf"] < 0:
                    marks["fc_surf"] = pt
                if "fc_handover" not in marks and state == "handover":
                    marks["fc_handover"] = pt
                if pt > args.reverse_s:
                    marks["rev_u"] = u
                    marks["rev_state"] = state
                    enter("forward-again")
            elif name == "forward-again":
                pilot.mode, pilot.thrust = "fly", args.cruise
                if "u_fwd" not in marks and u > 0:
                    marks["u_fwd"] = pt
                if pt > 6.0:
                    marks["fwd_u"] = u
                    marks["fwd_state"] = state
                    enter("done")
                    break

            # Envelope: what "under control" means here, checked all the way.
            if name in ("cruise", "reverse", "forward-again"):
                phi = fdm.get_property_value("attitude/phi-deg")
                theta = fdm.get_property_value("attitude/theta-deg")
                marks.setdefault(f"max_phi_{name}", 0.0)
                marks.setdefault(f"min_h_{name}", 1e9)
                marks[f"max_phi_{name}"] = max(marks[f"max_phi_{name}"], abs(phi))
                marks.setdefault(f"max_theta_{name}", 0.0)
                marks[f"max_theta_{name}"] = max(marks[f"max_theta_{name}"], abs(theta))
                marks[f"min_h_{name}"] = min(marks[f"min_h_{name}"], h)
            if not jb.state_is_sane(fdm, -5.0):
                check("model stays sane", False, "FDM blew up or went below ground")
                break
            if csv and int(round(t / dt)) % 2 == 0:
                g = fdm.get_property_value
                csv.write(f"{t:.4f},{name},{state},{rf['thrust'] if rf else ''},{rf['speed'] if rf else ''},"
                          f"{rf['vec'] if rf else ''},{rf['surf'] if rf else ''},{actuators.motor_speed[0]:.3f},"
                          f"{g('fcs/esc-dir'):.0f},{g('fcs/prop-rpm-signed'):.0f},{thrust_n:.3f},{u:.3f},{h:.2f},"
                          f"{g('attitude/phi-deg'):.1f},{g('attitude/theta-deg'):.1f},{g('attitude/psi-deg'):.1f},"
                          f"{math.degrees(g('velocities/p-rad_sec')):.1f},{math.degrees(g('velocities/q-rad_sec')):.1f},"
                          f"{math.degrees(g('velocities/r-rad_sec')):.1f},"
                          + ",".join(f"{actuators.servo[i]:.0f}" for i in range(5)) + "\n")

            next_wall += dt
            sleep = next_wall - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_wall = time.monotonic()
    finally:
        pilot.rc[4] = 1000      # disarm
        pilot.thrust = 0.0
        pilot.rc[2] = 1500
        time.sleep(0.3)
        stop_flag.set()
        time.sleep(0.1)
        if csv:
            csv.close()
        for s in (recv, send, rc.sock, msp.sock):
            s.close()
        sitl.kill()
        sitl.wait(5)

    if phase["name"] != "done":
        print("\nflight did not complete")
        return report()

    a, b = args.cruise, -args.reverse
    settings = dict(s.replace(" ", "").split("=", 1) for s in args.set if "=" in s)
    motor_tau = float(settings.get("reverse_motor_time", 80)) / 1000.0
    speed_tau = float(settings.get("reverse_time_constant", 400)) / 1000.0
    fw_thrust = motor_tau * math.log((a - b) / -b)
    fw_speed = speed_tau * math.log((a - b) / -b)
    print("\nreversal, seconds after the stick went to reverse:")
    print(f"  FC: handover at {marks.get('fc_handover')}, gimbal flipped at {marks.get('fc_vec')}, "
          f"surfaces flipped at {marks.get('fc_surf')}")
    print(f"  firmware estimates (reverse_motor_time {motor_tau * 1000:.0f} ms, reverse_time_constant "
          f"{speed_tau * 1000:.0f} ms): thrust through 0 at {fw_thrust:.3f}, speed through 0 at {fw_speed:.3f}")
    print(f"  model: thrust through 0 at {marks.get('thrust0')}, airspeed through 0 at {marks.get('u0')}")
    print(f"  max roll during the reverse phase {marks.get('max_phi_reverse', 0):.0f} deg - with the surfaces at "
          f"zero through the handover nothing holds roll until they come back reversed")
    check("reversal: FC went through handover", "fc_handover" in marks)
    check("reversal: the model really flies tail-first",
          marks.get("rev_u", 0) < -2.0, f"u {marks.get('rev_u', 0):+.1f} m/s at the end of the reverse phase")
    check("reversal: FC in reverse state, factors -1", marks.get("rev_state") == "reverse", marks.get("rev_state"))
    for ph in ("cruise", "reverse", "forward-again"):
        check(f"{ph}: under control (|roll| < 60 deg, |pitch| < 60 deg, above 3 m)",
              marks.get(f"max_phi_{ph}", 999) < 60 and marks.get(f"max_theta_{ph}", 999) < 60
              and marks.get(f"min_h_{ph}", -1) > 3.0,
              f"max |roll| {marks.get(f'max_phi_{ph}', 0):.0f} deg, max |pitch| {marks.get(f'max_theta_{ph}', 0):.0f} deg, "
              f"min height {marks.get(f'min_h_{ph}', 0):.1f} m")
    check("forward again: flying forward, state forward",
          marks.get("fwd_u", 0) > 2.0 and marks.get("fwd_state") == "forward",
          f"u {marks.get('fwd_u', 0):+.1f} m/s, state {marks.get('fwd_state')}")
    return report()


def report():
    passed = sum(ok for _, ok in results)
    print(f"\n{passed}/{len(results)} checks passed")
    return 0 if results and passed == len(results) else 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--sitl", default=default_sitl(), help="SITL binary (default: %(default)s)")
    p.add_argument("--run-dir", default=os.path.join(REPO, "work", "run_4d"),
                   help="Where SITL keeps eeprom.bin for this test (default: %(default)s; wiped first)")
    p.add_argument("--cruise", type=float, default=0.55, help="Forward cruise thrust command, 0..1 (default 0.55)")
    p.add_argument("--reverse", type=float, default=1.0, help="Reverse thrust command, 0..1 (default 1.0)")
    p.add_argument("--reverse-s", type=float, default=5.0, help="Seconds in reverse (default 5)")
    p.add_argument("--csv", default=None, help="Write the flight to this CSV (60 Hz)")
    p.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                   help="Extra CLI setting on top of the preset, e.g. --set reverse_time_constant=1500 "
                        "(repeatable)")
    args = p.parse_args()
    if not os.path.isfile(args.sitl):
        sys.exit(f"SITL binary not found: {args.sitl}\nBuild it (setup-sitl.ps1, or make TARGET=SITL on "
                 "firmware with bidirectional throttle) or pass --sitl / set WINGFLIGHT_FIRMWARE_DIR.")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
