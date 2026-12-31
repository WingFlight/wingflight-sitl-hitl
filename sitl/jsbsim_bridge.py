#!/usr/bin/env python
"""JSBSim <-> Wingflight SITL bridge.

Acts as the "simulator" side of Wingflight's TARGET=SITL UDP protocol
(src/main/target/SITL/target.c):
  - receives Wingflight's `servo_packet` (motor_speed[4] + servo[8] us) on
    <--host>:<--recv-port> (Wingflight sends here, see pwmLink in target.c),
  - drives a JSBSim flight dynamics model with those actuator values,
  - sends JSBSim's resulting state back as an `fdm_packet` to
    <--host>:<--send-port> (Wingflight listens here, see stateLink in
    target.c), preceded by a `baro_packet` with the barometer reading,
  - answers SITL's FBUS master on TCP <--fbus-port> as a FrSky ESC, so the
    firmware reads pack voltage, current, RPM, mAh and temperature over FBUS
    (docs/sensors.md).

Wingflight's default fixed-wing mixer (see the firmware's AGENTS.md) is:
    S1 = left aileron, S2 = right aileron (opposite sign),
    S3 = elevator, S4 = rudder, M1 = throttle.
A thrust-vectoring airframe adds two rules of its own, fed by the firmware's
independent thrust-vector PID loop (FEATURE_THRUST_VECTOR):
    S5 = TV pitch, S6 = TV yaw.
The 4D shockflyer (wingflight_4d_shock) puts its motor gimbal on the same
loop, but takes the gimbal yaw from the rudder servo S4 (one servo moves both,
layout A) or from S2 (layout B), see --gimbal-layout. Its motor is
bidirectional: SITL sends M1 as a signed -1..1 command, passed through as is.

Usage:
    work/venv/Scripts/python.exe sitl/jsbsim_bridge.py

Requires the `jsbsim` package in work/venv (created by setup-sitl.ps1).
"""
import argparse
import atexit
import math
import os
import random
import signal
import socket
import struct
import sys
import tempfile
import threading
import time

os.environ.setdefault("JSBSIM_DEBUG", "0")  # suppress verbose model-load logging

try:
    import jsbsim
except ImportError:
    sys.exit(
        "The 'jsbsim' package is not installed in this Python environment.\n"
        "Create/use the venv and install it, e.g.:\n"
        "  python -m venv work/venv\n"
        "  work/venv/Scripts/pip.exe install -r sitl/requirements.txt\n"
        "  work/venv/Scripts/python.exe sitl/jsbsim_bridge.py"
    )

import gui_server  # noqa: E402  (next to this file)

# Must match fdm_packet / servo_packet in src/main/target/SITL/target.h exactly
# (field order, types, native/little-endian layout).
FDM_PACKET_FMT = "<17d"
FDM_PACKET_SIZE = struct.calcsize(FDM_PACKET_FMT)
SERVO_PACKET_FMT = "<12f"
SERVO_PACKET_SIZE = struct.calcsize(SERVO_PACKET_FMT)
# baro_packet (timestamp, pressure Pa, temperature degC), sent to the same port
# as fdm_packet. SITL tells the two apart by size alone; firmware that predates
# baro_packet drops it, because it only accepts FDM_PACKET_SIZE.
BARO_PACKET_FMT = "<3d"

G_MPS2 = 9.80665
FT_TO_M = 0.3048
PSF_TO_PA = 47.880259

# S1-S4 servo array indices (0-based) in servo_packet.servo[8], per the
# default fixed-wing mixer (AGENTS.md).
S_LEFT_AILERON = 0
S_RIGHT_AILERON = 1
S_ELEVATOR = 2
S_RUDDER = 3

# S5/S6 drive a thrust-vectoring nozzle on aircraft whose profile sets
# tvc=True. Nothing in Wingflight's default mixer writes these: they come from
# FEATURE_THRUST_VECTOR's own PID loop via two mixer rules that put
# MIXER_IN_STABILIZED_TV_PITCH on S5 and ..._TV_YAW on S6
# (models/presets/edf_jet_tvc.txt sets them up). With the feature off, or the
# BOXTHRUSTVECTOR switch off, those mixer inputs sit at zero and the firmware
# sends S5/S6 at mid - so an un-preset SITL just flies with a centred nozzle
# rather than doing anything surprising.
S_TVC_PITCH = 4
S_TVC_YAW = 5

# S5/S6 again, on an aircraft whose profile sets flaps=True instead - the two
# are alternatives, not a pair. Flaps are the one actuator here that is
# one-sided: 1000 us is fully up and 2000 us fully down, with no meaningful
# centre, so they get their own scaler (see SurfaceScaler.unipolar).
S_FLAP_LEFT = 4
S_FLAP_RIGHT = 5

# The same two slots under whichever name, for the checks that only care
# whether SITL populated them at all.
S_AUX = (4, 5)

# A motor gimbal (profile gimbal="linked" / "separate") is a thrust vector too,
# so it drives the same fcs/tvc-*-cmd-norm inputs. Pitch is always S5 (TP).
# Yaw depends on how the airframe is built (models/docs/shockflyer-4d-model.md):
#   linked   - layout A: one servo on S4 moves the rudder AND the gimbal yaw,
#              so the gimbal follows S4. The firmware knows (reverse_yaw_gyro
#              = THRUST) and blends the two loops onto that one servo.
#   separate - layout B: a single aileron servo on S1, the gimbal yaw on its
#              own servo on S2 (TY), the rudder alone on S4.
S_GIMBAL_YAW_SEPARATE = 1

# target.c's refreshPwmPacket() writes motorsPwm[i] to motor_speed[i], so
# Wingflight's M1 (the wing throttle) is motor_speed[0]. A single-motor
# fixed-wing build never writes motor_speed[1..3].
DEFAULT_THROTTLE_MOTOR_INDEX = 0

# Default initial position: KSFO, which the FlightGear base package ships
# scenery for. JSBSim's own default IC is lat/lon 0/0 (open ocean, no
# FlightGear scenery), which renders as a featureless blue void.
DEFAULT_LAT_DEG = 37.6136
DEFAULT_LON_DEG = -122.3572
# ...which is KSFO's runway 28R threshold (FlightGear apt.dat: 37.61352,
# -122.35717); 28R's true heading is 297.9 deg, so the aircraft starts flying
# down the runway centreline.
DEFAULT_HEADING_DEG = 297.9

# Wingflight's own JSBSim models (models/jsbsim/aircraft/<name>/<name>.xml).
# A name found there wins over the models bundled with the jsbsim package.
REPO_AIRCRAFT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models", "jsbsim", "aircraft")
DEFAULT_AIRCRAFT = "wingflight_3d_2m"

# Everything the bridge needs to know about an aircraft that isn't in its
# JSBSim file. Any model still flies without an entry here - FALLBACK_PROFILE
# then applies - but the repo's own models each get one.
#
#   ic          (altitude ft MSL, calibrated airspeed kts) for an air start,
#               used when --altitude-ft / --airspeed-kts aren't given.
#               KSFO's field elevation is 13 ft.
#   start       "ground" or "air". An RC model starts on the runway like the
#               real thing (arm, take off); an airborne start would hand a
#               trimmed glider to a disarmed FC at zero throttle, which just
#               crashes. Anything unknown starts in the air, where it has room.
#   ground_ic   (CG height above ground ft, pitch deg) with all wheels
#               touching, plus ~0.1 ft so it settles rather than bounces.
#   substeps    JSBSim steps per bridge cycle (--substeps default). These
#               models have tiny inertias, which makes roll damping and ground
#               contacts stiff: at 120 Hz a hard wingtip strike integrates to
#               NaN. 4 x 120 = 480 Hz physics, still 120 Hz to SITL.
#   cells       LiPo cells, or None for an aircraft the Battery model doesn't
#               apply to. It applies to a JSBSim brushless_dc_motor whose
#               <maxvolts> is a full pack; the throttle scaling would be
#               meaningless for a piston engine. MUST match <maxvolts> in the
#               model's engine file: maxvolts = 4.2 * cells.
#   rpm_ref     Full-throttle static RPM, the reference ImuNoise scales
#               vibration against. A 90 mm fan turns five times faster than a
#               22 inch prop, so this cannot be a shared constant.
#   poles       Motor magnet poles. The FBUS ESC reports electrical RPM
#               (mechanical RPM * poles / 2), as a real ESC does; set the FC's
#               motor_poles to match to see mechanical RPM.
#   tvc         True if the model has a thrust-vectoring nozzle driven from
#               S5/S6 (see S_TVC_PITCH / S_TVC_YAW above).
#   flaps       True if the model has flaps driven from S5/S6 instead (see
#               S_FLAP_LEFT / S_FLAP_RIGHT). Mutually exclusive with tvc.
#               Both default to False in FALLBACK_PROFILE, so a profile spells
#               out only the one it has - which is what makes "who has what"
#               readable at a glance.
#   gimbal      None, or how a motor gimbal's yaw is wired: "linked" or
#               "separate" (see S_GIMBAL_YAW_SEPARATE). Implies tvc. The
#               default for --gimbal-layout.
#   bidir       True if M1 is a bidirectional (3D/4D) motor: the FC's signed
#               -1..1 command goes to the model unclipped, and the model's own
#               ESC logic turns it into a spin direction and a magnitude.
#   battery_mah Default flight pack capacity (--battery-mah).
#   fg          FlightGear aircraft to use as the visual (a wrapper in
#               models/flightgear/Aircraft).
#   fg_package  FGAddon package the wrapper draws its mesh from, downloaded on
#               first use into work/flightgear-aircraft, and fg_probe a file
#               inside it that proves it unpacked. None = nothing to fetch.
AIRCRAFT_PROFILES = {
    "wingflight_3d_2m": dict(
        ic=(200.0, 40.0),        # ~57 m AGL over the runway, ~20 m/s cruise
        start="ground",
        # Taildragger: mains 0.15 m ahead of / 0.28 m below the CG, tail wheel
        # 1.15 m behind / 0.10 m below, so it sits 7.9 deg nose-up with the CG
        # 0.257 m (0.84 ft) up.
        ground_ic=(0.95, 7.9),
        substeps=4, cells=12, rpm_ref=7000.0, poles=14,
        fg="Edge540RC", fg_package="ZivkoEdge", fg_probe="ZivkoEdge540-set.xml",
    ),
    "wingflight_edf_jet": dict(
        ic=(300.0, 70.0),        # ~87 m AGL over the runway, ~36 m/s cruise
        start="ground",
        # Tricycle, all three wheels 0.16 m below the CG, so it sits level.
        ground_ic=(0.63, 0.0),
        # A 4-pole inrunner: at 33000 RPM that is 66000 eRPM.
        substeps=4, cells=6, rpm_ref=33000.0, poles=4, tvc=True,
        fg="EDFJetRC", fg_package="MiG-15", fg_probe="MiG-15bis-set.xml",
    ),
    "wingflight_stol_1m6": dict(
        ic=(200.0, 30.0),        # ~57 m AGL over the runway, ~15 m/s cruise
        start="ground",
        # Taildragger on tall bush gear: mains 0.09 m ahead of / 0.22 m below
        # the CG, tail wheel 0.63 m behind / 0.06 m below, so it sits 12.5 deg
        # nose-up with the CG 0.195 m (0.64 ft) up. That steep deck angle is
        # what lets it stop in its own length; it also means the wing is
        # already near its stall alpha while the wheels are still down.
        ground_ic=(0.74, 12.5),
        substeps=4, cells=6, rpm_ref=9000.0, poles=14, flaps=True,
        fg="StorchRC", fg_package="Storch", fg_probe="Fi-156-set.xml",
    ),
    "wingflight_trainer_1m1": dict(
        ic=(200.0, 30.0),        # ~57 m AGL over the runway, ~15 m/s cruise
        start="ground",
        # Tricycle: nose wheel 0.20 m ahead of / 0.139 m below the CG, mains
        # 0.05 m behind / 0.130 m below, so it sits 2 deg nose-up with the CG
        # 0.13 m (0.43 ft) up.
        ground_ic=(0.53, 2.0),
        # 3S 2200 mAh, 2306 2250 Kv.
        substeps=4, cells=3, battery_mah=2200.0, rpm_ref=16000.0, poles=14,
        # The STOL model's high-wing Storch stands in; it is drawn at 1.6 m.
        fg="StorchRC", fg_package="Storch", fg_probe="Fi-156-set.xml",
    ),
    "wingflight_4d_shock": dict(
        ic=(150.0, 20.0),        # ~42 m AGL over the runway, ~10 m/s cruise
        start="ground",
        # Wire-gear taildragger: mains 0.05 m ahead of / 0.12 m below the CG,
        # tail wheel 0.67 m behind / 0.03 m below, so it sits 7.1 deg nose-up
        # with the CG 0.113 m (0.37 ft) up.
        ground_ic=(0.47, 7.1),
        # 3S 650 mAh. The prop turns ~10100 rpm static either way round.
        substeps=4, cells=3, battery_mah=650.0, rpm_ref=10100.0, poles=14,
        tvc=True, gimbal="linked", bidir=True,
        # The 3D model's Edge 540 mesh, at shockflyer scale: no second download.
        fg="Shock4DRC", fg_package="ZivkoEdge", fg_probe="ZivkoEdge540-set.xml",
    ),
    "c172p": dict(ic=(3000.0, 90.0), start="air", cells=None),
}
FALLBACK_PROFILE = dict(
    ic=(3000.0, 90.0), start="air",
    ground_ic=(5.0, 0.0),        # unknown gear: drop from 5 ft, level
    substeps=1, cells=None, battery_mah=5000.0, rpm_ref=7000.0, poles=14, tvc=False, flaps=False,
    gimbal=None, bidir=False,
    fg=None, fg_package=None, fg_probe=None,
)


def profile(aircraft, key):
    """One field of an aircraft's profile, falling back per field so a partial
    entry (c172p sets only what differs) doesn't have to repeat the rest."""
    return AIRCRAFT_PROFILES.get(aircraft, {}).get(key, FALLBACK_PROFILE[key])


def euler_to_quat(phi, theta, psi):
    """Standard aerospace ZYX Euler (roll,pitch,yaw) -> earth-to-body quaternion (w,x,y,z)."""
    cphi, sphi = math.cos(phi * 0.5), math.sin(phi * 0.5)
    cth, sth = math.cos(theta * 0.5), math.sin(theta * 0.5)
    cpsi, spsi = math.cos(psi * 0.5), math.sin(psi * 0.5)
    qw = cphi * cth * cpsi + sphi * sth * spsi
    qx = sphi * cth * cpsi - cphi * sth * spsi
    qy = cphi * sth * cpsi + sphi * cth * spsi
    qz = cphi * cth * spsi - sphi * sth * cpsi
    return qw, qx, qy, qz


class SurfaceScaler:
    """Servo pulse (us) -> JSBSim [-1, 1] surface command, split around mid.

    min/mid/max default to the usual 1000/1500/2000 us servo range; override
    them (--servo-min/--servo-mid/--servo-max) if the airframe's servo config
    uses a different range, otherwise full stick deflection won't map to full
    JSBSim surface deflection.
    """

    def __init__(self, lo=1000.0, mid=1500.0, hi=2000.0):
        self.lo, self.mid, self.hi = lo, mid, hi
        # Precomputed once: these divide every surface on every frame, and the
        # max() is only there to survive a degenerate --servo-min/mid/max.
        self.up_span = max(1e-6, hi - mid)
        self.down_span = max(1e-6, mid - lo)
        self.full_span = max(1e-6, hi - lo)

    def unipolar(self, us):
        """Servo pulse -> [0, 1], measured from the low end rather than mid.

        For an actuator with no centre position - flaps, airbrakes, a retract.
        Treating one of those as bipolar would call half its travel negative
        and put its up position at 50 %.
        """
        if us <= 0:  # unpopulated channel, as below
            return 0.0
        return max(0.0, min(1.0, (us - self.lo) / self.full_span))

    def __call__(self, us):
        if us <= 0:  # unpopulated channel (target.c writes 0 past getServoCount())
            return 0.0
        if us >= self.mid:
            return max(0.0, min(1.0, (us - self.mid) / self.up_span))
        return max(-1.0, min(0.0, (us - self.mid) / self.down_span))


class ActuatorState:
    """Latest actuator values received from Wingflight (safe idle defaults).

    Mid is the safe idle for a bipolar surface, but a one-sided actuator has no
    centre: 1500 us would hang half the flap out for the second or two before
    the first packet arrives. 0 us is what SITL itself sends for a channel it
    does not have, and both scalers map it to the safe position - surface
    neutral, flap up - so that is what a unipolar channel idles at.
    """

    def __init__(self, unipolar_channels=()):
        self.motor_speed = [0.0, 0.0, 0.0, 0.0]
        self.servo = [1500.0] * 8
        for i in unipolar_channels:
            self.servo[i] = 0.0

    def update_from_packet(self, data):
        values = struct.unpack(SERVO_PACKET_FMT, data)
        self.motor_speed = list(values[0:4])
        self.servo = list(values[4:12])


class MspGpsFeeder:
    """Feeds JSBSim's position/velocity to Wingflight as MSP GPS data.

    Wingflight's `fdm_packet` carries no geodetic position, and target.c
    ignores what position it does carry (apart from the baro derivation), so
    GPS-dependent firmware is untestable over the UDP link alone. This feeder
    closes that gap through the front door instead: it connects to a SITL MSP
    TCP port and pushes MSP_SET_RAW_GPS frames (fix, numSat, lat/lon, altitude,
    ground speed), which gps.c consumes when the GPS provider is set to MSP
    (SITL's config default, see src/main/target/SITL/config.c).

    Needs its OWN MSP port: SITL's per-port TCP MSP server accepts one client
    at a time, and 5761 (UART1) is usually taken by the RC/telemetry client.
    SITL's config default opens a second MSP port on 5762 (UART2). Frames are
    fire-and-forget; responses are drained and discarded. Connection failures
    retry forever without disturbing the physics loop.
    """

    MSP_SET_GPS_CONFIG = 223
    MSP_SET_RAW_GPS = 201
    GPS_PROVIDER_MSP = 2  # gpsProvider_e in src/main/pg/gps.h

    def __init__(self, host, port, rate_hz, set_provider=True, say=print):
        self.host = host
        self.port = port
        self.interval = 1.0 / max(0.1, rate_hz)
        self.set_provider = set_provider
        self.say = say
        self.sock = None
        self.next_send = 0.0
        self.next_connect = 0.0
        self.warned = False

    @staticmethod
    def _frame(cmd, payload):
        frame = bytearray(b"$M<")
        frame.append(len(payload))
        frame.append(cmd)
        ck = len(payload) ^ cmd
        for b in payload:
            ck ^= b
        frame += payload
        frame.append(ck)
        return bytes(frame)

    def connect(self, now):
        if now < self.next_connect:
            return
        self.next_connect = now + 2.0
        try:
            self.sock = socket.create_connection((self.host, self.port), timeout=0.5)
            self.sock.setblocking(False)
            if self.set_provider:
                # Runtime-only (not saved to EEPROM): makes the feed work even
                # against an older eeprom.bin whose provider is not MSP yet.
                cfg = struct.pack("<BBBB", self.GPS_PROVIDER_MSP, 0, 1, 0)
                self.sock.sendall(self._frame(self.MSP_SET_GPS_CONFIG, cfg))
            self.say(f"[jsbsim-bridge] MSP GPS feed connected to {self.host}:{self.port}")
            self.warned = False
        except OSError as exc:
            self.sock = None
            if not self.warned:
                self.say(f"[jsbsim-bridge] MSP GPS feed: cannot connect to {self.host}:{self.port} ({exc}) - "
                         "retrying in the background (older eeprom.bin without the UART2 MSP port? "
                         "delete it / use -FreshEeprom to pick up SITL's config defaults)")
                self.warned = True

    def update(self, fdm, now):
        if self.sock is None:
            self.connect(now)
            return
        if now < self.next_send:
            return
        self.next_send = now + self.interval

        lat = int(fdm.get_property_value("position/lat-geod-deg") * 1e7)
        lon = int(fdm.get_property_value("position/long-gc-deg") * 1e7)
        alt_m = int(max(0.0, min(65535.0, fdm.get_property_value("position/h-sl-ft") * FT_TO_M)))
        speed_cms = int(max(0.0, min(65535.0, fdm.get_property_value("velocities/vg-fps") * 30.48)))
        payload = struct.pack("<BBiiHH", 1, 10, lat, lon, alt_m, speed_cms)

        try:
            self.sock.sendall(self._frame(self.MSP_SET_RAW_GPS, payload))
            # Drain replies so the TCP buffer never fills.
            while True:
                try:
                    if not self.sock.recv(4096):
                        raise OSError("connection closed")
                except BlockingIOError:
                    break
        except OSError:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
            self.say("[jsbsim-bridge] MSP GPS feed lost - reconnecting ...")


def drain_actuator_updates(sock, state):
    """Non-blocking: apply the most recent servo_packet available, if any."""
    received = False
    while True:
        try:
            data, _ = sock.recvfrom(SERVO_PACKET_SIZE)
        except BlockingIOError:
            break
        except (ConnectionResetError, OSError):
            # Windows: a UDP send to a port with no listener can surface later
            # as WSAECONNRESET on this socket. Harmless here - keep going.
            break
        if len(data) == SERVO_PACKET_SIZE:
            state.update_from_packet(data)
            received = True
    return received


def warn_if_aux_channels_missing(state, warned, what):
    """SITL sends 0 us for every servo slot at or above getServoCount(), so an
    S5/S6 that never leaves 0 means the firmware has no servo 5/6 to drive -
    not that the FC decided to leave that actuator alone. The two look
    identical from here, and the silent one wastes a lot of time, so say which
    it is.

    Needs a SITL built with 8 servo channels (SITL_TIMER_SERVO_COUNT in
    src/main/target/SITL/target.c) *and* an eeprom.bin written by that build,
    because servoConfig()->ioTags is saved config: an older eeprom still has
    only four populated tags. -FreshEeprom on the launcher deals with that.
    """
    if warned[0] or any(state.servo[i] > 0 for i in S_AUX):
        return
    warned[0] = True
    print(f"[jsbsim-bridge] WARNING: this aircraft has {what} on S5/S6, but SITL is sending "
          "0 us there - it has fewer than 6 servo outputs, so they can never move.\n"
          "[jsbsim-bridge]          Rebuild SITL with 8 servo channels and start from a fresh "
          "eeprom.bin (sitl\\launch.ps1 -FreshEeprom). See models/docs/edf-jet-model.md.")


class AileronWiringCheck:
    """Warns once when S1/S2 move against the --aileron-servos setting.

    With `opposite` (Wingflight's default mixer) the bridge flies
    (S1 - S2) / 2. A config whose S1 and S2 carry the *same* signal - a real
    airframe with mirrored servos or a Y-lead, copied into SITL - cancels to a
    constant there, and the model has no ailerons at all: a blackbox log of
    such a session showed the FC pinning both servos at full throw in a hover
    while the model torque-rolled at 100 deg/s. The check correlates the
    two servos' frame-to-frame changes and speaks up once there is enough
    movement to be sure.
    """

    MIN_MOTION_US2 = 200.0 ** 2  # summed squared change of each servo before judging

    def __init__(self, mode, gimbal=None):
        self.mode = mode
        self.last = None
        self.s11 = self.s22 = self.s12 = 0.0
        # Layout B's S2 is the gimbal yaw, not an aileron: nothing to compare.
        self.done = gimbal == "separate"

    def update(self, state):
        if self.done:
            return
        s1, s2 = state.servo[S_LEFT_AILERON], state.servo[S_RIGHT_AILERON]
        if s1 <= 0 or s2 <= 0:
            return
        if self.last is not None:
            d1, d2 = s1 - self.last[0], s2 - self.last[1]
            self.s11 += d1 * d1
            self.s22 += d2 * d2
            self.s12 += d1 * d2
        self.last = (s1, s2)
        if min(self.s11, self.s22) < self.MIN_MOTION_US2:
            return
        self.done = True
        corr = self.s12 / math.sqrt(self.s11 * self.s22)
        if self.mode == "opposite" and corr > 0.9:
            print("[jsbsim-bridge] WARNING: S1 and S2 move together (same signal, as with mirrored aileron "
                  "servos or a Y-lead), but the bridge expects opposite ailerons - the model gets no roll "
                  "command. Restart the bridge with --aileron-servos same (launch.ps1 -AileronServos same), "
                  "or give S2 the opposite sign in the mixer.")
        elif self.mode == "same" and corr < -0.9:
            print("[jsbsim-bridge] WARNING: S1 and S2 move in opposite directions, but --aileron-servos same "
                  "is set - the model gets no roll command. Drop --aileron-servos same.")


def apply_actuators(fdm, state, scale, cfg):
    """Surfaces go straight to JSBSim; returns the throttle for Environment:
    0..1, or the signed -1..1 command for a bidirectional motor."""
    if cfg.gimbal == "separate":
        # Layout B: one servo drives both ailerons, and S2 is the gimbal.
        aileron = scale(state.servo[S_LEFT_AILERON])
    elif cfg.aileron_servos == "same":
        # Both servos carry the aileron signal (mirrored servos / Y-lead);
        # averaging them evens out the two servos' different mid trims.
        aileron = 0.5 * (scale(state.servo[S_LEFT_AILERON]) + scale(state.servo[S_RIGHT_AILERON]))
    else:
        aileron = 0.5 * (scale(state.servo[S_LEFT_AILERON]) - scale(state.servo[S_RIGHT_AILERON]))
    fdm["fcs/aileron-cmd-norm"] = cfg.aileron_sign * aileron
    fdm["fcs/elevator-cmd-norm"] = cfg.elevator_sign * scale(state.servo[S_ELEVATOR])
    fdm["fcs/rudder-cmd-norm"] = cfg.rudder_sign * scale(state.servo[S_RUDDER])
    if cfg.tvc:
        # The model's FCS turns these into JSBSim's thruster angles, so the
        # thrust vector really rotates. Same sign convention as the surfaces
        # they sit beside (+1 = nose down / nose left), which is what lets the
        # mixer preset give S5/S6 the same weights as S3/S4.
        fdm["fcs/tvc-pitch-cmd-norm"] = cfg.elevator_sign * scale(state.servo[S_TVC_PITCH])
        yaw_servo = {"linked": S_RUDDER, "separate": S_GIMBAL_YAW_SEPARATE}.get(cfg.gimbal, S_TVC_YAW)
        fdm["fcs/tvc-yaw-cmd-norm"] = cfg.rudder_sign * scale(state.servo[yaw_servo])
    if cfg.flaps:
        # Averaged, not differenced: both flaps go the same way. A split
        # between them would be a flaperon mix, which this model doesn't have -
        # averaging keeps a mis-signed rule visibly wrong instead of quietly
        # halving the travel.
        left = scale.unipolar(state.servo[S_FLAP_LEFT])
        right = scale.unipolar(state.servo[S_FLAP_RIGHT])
        fdm["fcs/flap-cmd-norm"] = 0.5 * (left + right)
    if cfg.bidir:
        # Signed, and left signed: the model's ESC (the Throttle channel in
        # wingflight_4d_shock.xml) brakes, latches the direction and reverses.
        # Clipping it to 0..1 here would turn every reverse command into
        # "motor stopped".
        return max(-1.0, min(1.0, state.motor_speed[cfg.throttle_index]))
    return max(0.0, min(1.0, state.motor_speed[cfg.throttle_index]))


class Battery:
    """LiPo flight pack: open-circuit voltage follows the charge used.

    JSBSim's brushless motor sees throttle * <maxvolts>. The engine file sets
    maxvolts to a full pack (full_v), and the throttle is scaled by
    OCV / full_v, so the motor sees throttle * OCV. The load sag (pack internal
    resistance) is already part of the motor's effective coilresistance.

    Cell count comes from the aircraft profile and has to match the engine
    file: 12S / 50.4 V for wingflight_3d_2m, 6S / 25.2 V for the EDF jet.
    """

    # Resting LiPo cell voltage vs state of charge (typical discharge curve).
    OCV_PER_CELL = [(0.00, 3.27), (0.05, 3.45), (0.10, 3.60), (0.20, 3.70), (0.30, 3.75),
                    (0.40, 3.79), (0.50, 3.84), (0.60, 3.90), (0.70, 3.97), (0.80, 4.05),
                    (0.90, 4.12), (1.00, 4.20)]

    def __init__(self, capacity_mah, cells):
        self.capacity_as = capacity_mah * 3.6
        self.cells = cells
        self.nominal_v = 3.7 * cells
        self.full_v = 4.2 * cells
        self.soc = 1.0

    def reset(self):
        self.soc = 1.0

    def open_circuit_v(self):
        table = self.OCV_PER_CELL
        for (s0, v0), (s1, v1) in zip(table, table[1:]):
            if self.soc <= s1:
                return self.cells * (v0 + (v1 - v0) * (self.soc - s0) / (s1 - s0))
        return self.cells * table[-1][1]

    def update(self, current_a, dt):
        self.soc = max(0.0, self.soc - max(0.0, current_a) * dt / self.capacity_as)

    def throttle_scale(self):
        return self.open_circuit_v() / self.full_v


# --wind levels: mean wind 20 ft above the ground (m/s). Gusts scale with it
# (Dryden low-altitude model: sigma_w = 0.1 * W20, horizontal gusts about
# twice that near the ground). The mean wind blows straight down the start
# heading (a headwind at take-off, as an RC pilot would pick) and follows a
# log boundary-layer profile, so it is weaker right at the ground.
WIND_LEVELS = {"off": 0.0, "light": 3.0, "moderate": 6.0, "strong": 9.0}
WIND_REF_HEIGHT_M = 6.1  # 20 ft
WIND_ROUGHNESS_M = 0.03  # short grass / open airfield


class DrydenGusts:
    """MIL-F-8785C low-altitude Dryden turbulence, first-order filters.

    JSBSim's own turbulence (atmosphere/turb-type) is not used: in 1.3.1 its
    horizontal components drift to 10-20 m/s means instead of fluctuating
    around zero. Here each axis is a first-order Gauss-Markov process with the
    Dryden intensity and length scale for the current height and airspeed
    (u along the mean wind, v across it, w vertical). Linear gusts only.
    """

    def __init__(self, w20_mps, seed=None):
        self.w20_fps = w20_mps / FT_TO_M
        self.rng = random.Random(seed)
        self.reset()

    def reset(self):
        self.u = self.v = self.w = 0.0

    def set_wind(self, w20_mps):
        self.w20_fps = w20_mps / FT_TO_M

    def update(self, h_agl_ft, airspeed_fps, dt):
        """Returns (u, v, w) gust velocities in ft/s."""
        if not self.w20_fps:
            return 0.0, 0.0, 0.0
        h = min(1000.0, max(10.0, h_agl_ft))
        k = 0.177 + 0.000823 * h
        sigma_w = 0.1 * self.w20_fps
        sigma_uv = sigma_w / k ** 0.4
        l_w = h
        l_uv = h / k ** 1.2
        v = max(5.0, airspeed_fps)
        g = self.rng.gauss

        def step(x, sigma, length):
            a = math.exp(-v * dt / length)
            return a * x + sigma * math.sqrt(1.0 - a * a) * g(0.0, 1.0)

        self.u = step(self.u, sigma_uv, l_uv)
        self.v = step(self.v, sigma_uv, l_uv)
        self.w = step(self.w, sigma_w, l_w)
        return self.u, self.v, self.w


class Environment:
    """Everything the bridge adds around JSBSim each cycle: battery sag and
    wind with gusts. apply_initial_conditions() resets the flight; call
    reset() after it (a crash reset gives a fresh pack, like a new flight).
    """

    def __init__(self, fdm, args, seed=None):
        self.fdm = fdm
        self.battery = None if args.no_battery else Battery(args.battery_mah, args.battery_cells)
        self.wind_level = args.wind
        self.wind_mps = WIND_LEVELS[args.wind]
        self.gusts = DrydenGusts(self.wind_mps, seed)
        hdg = math.radians(args.heading_deg)
        self.wind_dir = (-math.cos(hdg), -math.sin(hdg))  # air moves opposite the start heading
        fdm["atmosphere/turb-type"] = 0
        self.reset()

    def reset(self):
        if self.battery is not None:
            self.battery.reset()
        self.gusts.reset()
        self._set_wind(0.0)

    def set_wind_level(self, level):
        """Changes the wind in flight (the GUI's wind buttons)."""
        self.wind_level = level
        self.wind_mps = WIND_LEVELS[level]
        self.gusts.set_wind(self.wind_mps)
        if not self.wind_mps:
            for axis in ("north", "east", "down"):
                self.fdm[f"atmosphere/wind-{axis}-fps"] = 0.0

    def _set_wind(self, dt):
        if not self.wind_mps:
            return
        fdm = self.fdm
        h_ft = fdm.get_property_value("position/h-agl-ft")
        h = max(0.3, h_ft * FT_TO_M)
        factor = min(1.6, math.log(h / WIND_ROUGHNESS_M) / math.log(WIND_REF_HEIGHT_M / WIND_ROUGHNESS_M))
        mean_fps = self.wind_mps * factor / FT_TO_M
        gu, gv, gw = self.gusts.update(h_ft, fdm.get_property_value("velocities/vt-fps"), dt) if dt else (0.0, 0.0, 0.0)
        # Gusts die out at the ground just like the mean wind.
        near_ground = min(1.0, h / WIND_REF_HEIGHT_M)
        along = mean_fps + gu * near_ground
        across = gv * near_ground
        dn, de = self.wind_dir
        fdm["atmosphere/wind-north-fps"] = along * dn - across * de
        fdm["atmosphere/wind-east-fps"] = along * de + across * dn
        fdm["atmosphere/wind-down-fps"] = gw * near_ground

    def update(self, throttle, dt):
        """Once per bridge cycle, before stepping JSBSim."""
        fdm = self.fdm
        if self.battery is not None:
            self.battery.update(fdm.get_property_value("propulsion/engine/current-amperes"), dt)
            throttle *= self.battery.throttle_scale()
        fdm["fcs/throttle-cmd-norm"] = throttle
        self._set_wind(dt)

    def battery_text(self):
        if self.battery is None:
            return "off"
        b = self.battery
        return f"{b.open_circuit_v():.1f}V {100 * b.soc:.0f}%"


class ImuNoise:
    """Gyro/accelerometer noise for the fdm_packet: sensor noise plus motor and
    prop vibration growing with RPM squared. SITL sees one sample per packet
    (120 Hz) with no filtering in between, so vibration is modelled as the
    broadband noise left after a real gyro's lowpass, not as a sinusoid (a
    117 Hz prop tone sampled at 120 Hz would alias to a 3 Hz wobble).
    scale 0 = perfect sensors.
    """

    GYRO_BASE_RAD_S = math.radians(0.05)
    GYRO_VIB_RAD_S = math.radians(1.5)
    ACC_BASE_MPS2 = 0.02
    ACC_VIB_MPS2 = 1.0

    def __init__(self, scale, rpm_ref, seed=None):
        self.scale = scale
        self.rpm_ref = rpm_ref  # static full-throttle RPM, from the aircraft profile
        self.rng = random.Random(seed)

    def sample(self, fdm):
        """Returns ((gx, gy, gz), (ax, ay, az)) noise to add."""
        if self.scale <= 0:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        vib = min(1.5, abs(fdm.get_property_value("propulsion/engine/propeller-rpm")) / self.rpm_ref) ** 2
        g_sigma = self.scale * (self.GYRO_BASE_RAD_S + self.GYRO_VIB_RAD_S * vib)
        a_sigma = self.scale * (self.ACC_BASE_MPS2 + self.ACC_VIB_MPS2 * vib)
        g = self.rng.gauss
        return (g(0, g_sigma), g(0, g_sigma), g(0, g_sigma)), (g(0, a_sigma), g(0, a_sigma), g(0, a_sigma))


class Barometer:
    """What the FC's barometer reads: JSBSim's static pressure and temperature
    at the aircraft, plus the three errors a real one has. scale 0 = perfect.

    The pressure is absolute, at the true MSL altitude over a ground whose
    height matches FlightGear's runway, so the FC sees the airfield's real
    elevation rather than the 0 m MSL that SITL's position-derived fallback
    gives it.

      - Noise: MS5611 / BMP388 class, about 1.5 Pa RMS per sample (~12 cm).
      - Drift: a random walk, ~5 Pa (~40 cm) over ten minutes, which is why
        the FC re-zeroes on the ground rather than trusting a stored offset.
      - Static-port error: a board inside a fuselage reads low pressure in
        proportion to dynamic pressure, so the baro altitude climbs with
        airspeed - about +0.4 m at 20 m/s and +1.6 m at 40 m/s here. It is the
        one that bites an altitude hold on a fixed-wing aircraft, because a
        dive or a throttle change shows up as a false climb.
    """

    NOISE_PA = 1.5
    DRIFT_PA_PER_SQRT_S = 0.2
    STATIC_ERROR_OF_QBAR = 0.02

    def __init__(self, scale, seed=None):
        self.scale = scale
        self.rng = random.Random(seed)
        self.drift_pa = 0.0

    def sample(self, fdm, dt):
        """Returns (pressure Pa, temperature degC)."""
        pressure = fdm.get_property_value("atmosphere/P-psf") * PSF_TO_PA
        temperature = (fdm.get_property_value("atmosphere/T-R") - 491.67) * 5.0 / 9.0
        if self.scale > 0:
            g = self.rng.gauss
            self.drift_pa += g(0.0, self.DRIFT_PA_PER_SQRT_S * math.sqrt(dt))
            qbar = fdm.get_property_value("aero/qbar-psf") * PSF_TO_PA
            pressure += self.scale * (self.drift_pa - self.STATIC_ERROR_OF_QBAR * qbar + g(0.0, self.NOISE_PA))
        return pressure, temperature


def build_baro_packet(fdm, barometer, dt):
    pressure, temperature = barometer.sample(fdm, dt)
    return struct.pack(BARO_PACKET_FMT, fdm.get_sim_time(), pressure, temperature)


class EscModel:
    """What the ESC measures and reports: pack voltage at its terminals, motor
    current, electrical RPM, charge used and its own temperature.

    The voltage sags under load through the pack's internal resistance. The
    motor already feels that sag (it is part of the engine file's
    <coilresistance>), so this only makes the reading agree with it.
    Temperature is a one-body thermal model: I^2 R losses in, convection out,
    better with airspeed - an ESC left at full throttle on the ground heats up
    over a minute or two, one in the air stays near ambient.
    """

    PACK_OHMS_PER_CELL = 0.003   # a good 5000 mAh pack: 36 mOhm at 12S
    ESC_OHMS = 0.004             # conduction + switching losses as one resistor
    HEAT_CAPACITY_J_K = 40.0     # ~45 g of heatsink and board
    COOLING_W_K = 0.4            # still air
    COOLING_W_K_PER_MPS = 0.06   # plus the airflow over it

    def __init__(self, battery, cells, poles):
        self.battery = battery   # None with --no-battery: a pack that never runs down
        self.cells = cells
        self.pole_pairs = max(1, poles // 2)
        self.reset(None)

    def reset(self, fdm):
        """A new flight: fresh pack, cold ESC. fdm None = before the first step."""
        self.consumed_mah = 0.0
        self.temperature_c = None if fdm is None else self._ambient_c(fdm)
        self.voltage = self.current = self.erpm = 0.0

    @staticmethod
    def _ambient_c(fdm):
        return (fdm.get_property_value("atmosphere/T-R") - 491.67) * 5.0 / 9.0

    def update(self, fdm, dt):
        current = max(0.0, fdm.get_property_value("propulsion/engine/current-amperes"))
        open_circuit = self.battery.open_circuit_v() if self.battery is not None else 4.2 * self.cells
        self.current = current
        self.voltage = max(0.0, open_circuit - current * self.PACK_OHMS_PER_CELL * self.cells)
        self.erpm = abs(fdm.get_property_value("propulsion/engine/propeller-rpm")) * self.pole_pairs
        self.consumed_mah += current * dt / 3.6

        ambient = self._ambient_c(fdm)
        if self.temperature_c is None:
            self.temperature_c = ambient
        airspeed = fdm.get_property_value("velocities/vt-fps") * FT_TO_M
        cooling = self.COOLING_W_K + self.COOLING_W_K_PER_MPS * airspeed
        heating = current * current * self.ESC_OHMS
        self.temperature_c += (heating - cooling * (self.temperature_c - ambient)) * dt / self.HEAT_CAPACITY_J_K

    def fbus_frames(self):
        """The ESC's three FrSky data frames as (app ID, 32-bit value), in the
        field layout the firmware's fbusSensorProcessData() decodes."""
        def u16(x):
            return max(0, min(0xFFFF, int(round(x))))
        return (
            (FbusEscSensor.ESC_POWER, u16(self.voltage * 100) | u16(self.current * 100) << 16),
            (FbusEscSensor.ESC_RPM_CONS, u16(self.erpm / 100) | u16(self.consumed_mah) << 16),
            (FbusEscSensor.ESC_TEMP, max(0, min(0xFF, int(round(self.temperature_c or 0.0))))),
        )

    def text(self):
        return f"{self.voltage:.1f}V {self.erpm:.0f}erpm {self.consumed_mah:.0f}mAh {self.temperature_c or 0.0:.0f}C"


class FbusEscSensor:
    """A FrSky ESC on the FC's FBUS master wire, reached over SITL's TCP serial
    port (UART4 = 5764 in SITL's config defaults).

    FBUS is half-duplex on one wire. Every master frame is a control frame with
    8, 16 or 24 servo channels (fbus_master_channels, default 24) followed by a
    10-byte downlink slot that polls one sensor physical ID. The polled sensor answers in the gap with a 10-byte
    data frame. On a single wire the master also hears its own frame, and
    drivers/fbus_master.c counts on that: it skips the first sizeof(frame)
    bytes it receives after sending. So this echoes every frame back before
    answering, exactly as the wire would - leave the echo out and the master
    swallows the ESC's reply as its own echo instead.

    The master first scans IDs 0..26 for sensorDiscoveryTimeMs (5 s) and then
    polls only the ones that answered, so SITL has to be running before this
    ESC is heard, and the ESC is found within one scan. Each poll gets the next
    of the ESC's three frames (power, RPM/consumption, temperature), the way a
    real FrSky ESC takes turns.

    Runs on its own thread: the master sends at 500 Hz, and a reply that
    misses the gap before the next frame is dropped as noise - the 120 Hz
    physics loop would miss most of them.
    """

    # Control frame: length, 0xFF, channels + flags, RSSI, CRC. The length byte
    # doesn't count itself, the type or the CRC (drivers/fbus_master.h).
    CONTROL_LENGTHS = (0x0D, 0x18, 0x23)    # 8, 16, 24 channels
    CONTROL_OVERHEAD = 3
    DOWNLINK_LEN = 10            # 0x08, phyID, prim, app ID (2), data (4), CRC
    PRIM_DATA = 0x10
    FC_COMMON_ID = 0x1B          # the FC's own ID; never a sensor

    # FrSky S.Port app IDs for an ESC (drivers/fbus_sensor.h)
    ESC_POWER = 0x0B50
    ESC_RPM_CONS = 0x0B60
    ESC_TEMP = 0x0B70

    def __init__(self, host, port, phy_id, say=print):
        if not 0 <= phy_id < self.FC_COMMON_ID:
            raise ValueError(f"FBUS physical ID must be 0..{self.FC_COMMON_ID - 1}, got {phy_id}")
        self.host, self.port, self.phy_id = host, port, phy_id
        self.say = say
        self.frames = ()             # replaced whole by publish(): safe to read from the thread
        self.polls = 0
        self.connected = False
        self._next = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="fbus-esc", daemon=True)

    # --- wire format --------------------------------------------------------

    @staticmethod
    def checksum(data):
        """rx/frsky_crc.c frskyCheckSum(): folded byte sum, inverted."""
        total = sum(data)
        while total > 0xFF:
            total = (total & 0xFF) + (total >> 8)
        return 0xFF - total

    @staticmethod
    def phy_id_byte(phy_id):
        """A 5-bit physical ID with FrSky's three check bits in bits 5..7."""
        b = [(phy_id >> i) & 1 for i in range(5)]
        return (phy_id & 0x1F) | (b[0] ^ b[1] ^ b[2]) << 5 | (b[2] ^ b[3] ^ b[4]) << 6 | (b[0] ^ b[2] ^ b[4]) << 7

    @classmethod
    def data_frame(cls, phy_id, app_id, value):
        body = struct.pack("<BBHI", cls.phy_id_byte(phy_id), cls.PRIM_DATA, app_id, value & 0xFFFFFFFF)
        return bytes([0x08]) + body + bytes([cls.checksum(body)])

    @classmethod
    def split_frames(cls, buf):
        """Pull whole master frames off the front of buf. Returns (frames,
        rest). Anything that doesn't check out is skipped a byte at a time
        until the stream lines up with a frame again."""
        frames = []
        i = 0
        while len(buf) - i >= 2:
            if buf[i] not in cls.CONTROL_LENGTHS or buf[i + 1] != 0xFF:
                i += 1
                continue
            control_len = buf[i] + cls.CONTROL_OVERHEAD
            frame_len = control_len + cls.DOWNLINK_LEN
            if len(buf) - i < frame_len:
                break                # the rest of it is still on the way
            control = buf[i:i + control_len]
            downlink = buf[i + control_len:i + frame_len]
            if (cls.checksum(control[1:-1]) != control[-1] or downlink[0] != 0x08
                    or cls.checksum(downlink[1:-1]) != downlink[-1]):
                i += 1
                continue
            frames.append(bytes(buf[i:i + frame_len]))
            i += frame_len
        return frames, buf[i:]

    def reply_to(self, frame):
        """What goes back on the wire for one master frame: its echo, plus our
        next data frame if the downlink slot polls our ID."""
        polled, prim = frame[-self.DOWNLINK_LEN + 1], frame[-self.DOWNLINK_LEN + 2]
        if prim != self.PRIM_DATA or polled != self.phy_id_byte(polled & 0x1F) or polled & 0x1F != self.phy_id:
            return frame
        frames = self.frames
        if not frames:
            return frame
        app_id, value = frames[self._next % len(frames)]
        self._next += 1
        self.polls += 1
        return frame + self.data_frame(self.phy_id, app_id, value)

    # --- plumbing -----------------------------------------------------------

    def publish(self, esc_model):
        """From the physics loop: the values the next polls report."""
        self.frames = esc_model.fbus_frames()

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1.0)

    def _run(self):
        warned = False
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=0.5)
            except OSError as exc:
                if not warned:
                    self.say(f"[jsbsim-bridge] FBUS ESC: cannot connect to {self.host}:{self.port} ({exc}) - "
                             "retrying in the background. SITL opens this port only when a UART is set "
                             "to FBUS master: start from a fresh eeprom.bin (sitl\\launch.ps1 -FreshEeprom) "
                             "or apply models\\presets\\sitl_sensors.txt.")
                    warned = True
                self._stop.wait(2.0)
                continue
            warned = False
            self.connected = True
            self.say(f"[jsbsim-bridge] FBUS ESC connected to {self.host}:{self.port} as physical ID "
                     f"0x{self.phy_id:02X} - the FC finds it within its 5 s sensor scan")
            try:
                self._serve(sock)
            except OSError:
                pass
            finally:
                self.connected = False
                sock.close()
            if not self._stop.is_set():
                self.say("[jsbsim-bridge] FBUS ESC link lost - reconnecting ...")
                self._stop.wait(1.0)

    def _serve(self, sock):
        sock.settimeout(0.5)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        buf = bytearray()
        while not self._stop.is_set():
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                return
            buf += chunk
            frames, rest = self.split_frames(buf)
            buf = bytearray(rest)
            if frames:
                sock.sendall(b"".join(self.reply_to(f) for f in frames))


def build_fdm_packet(fdm, initial_altitude_ft, imu_noise):
    phi = fdm.get_property_value("attitude/phi-rad")
    theta = fdm.get_property_value("attitude/theta-rad")
    psi = fdm.get_property_value("attitude/psi-rad")
    qw, qx, qy, qz = euler_to_quat(phi, theta, psi)
    (gx, gy, gz), (ax, ay, az) = imu_noise.sample(fdm)

    # JSBSim's n-pilot-*-norm are load factors (specific force / g) in the
    # standard aerospace body frame (X-fwd, Y-right, Z-down) -- directly what
    # an accelerometer senses, matching the m/s^2 NED-body-frame value
    # target.c's updateState() expects (it applies its own sign convention).
    return struct.pack(
        FDM_PACKET_FMT,
        fdm.get_sim_time(),
        fdm.get_property_value("velocities/p-rad_sec") + gx,
        fdm.get_property_value("velocities/q-rad_sec") + gy,
        fdm.get_property_value("velocities/r-rad_sec") + gz,
        fdm.get_property_value("accelerations/n-pilot-x-norm") * G_MPS2 + ax,
        fdm.get_property_value("accelerations/n-pilot-y-norm") * G_MPS2 + ay,
        fdm.get_property_value("accelerations/n-pilot-z-norm") * G_MPS2 + az,
        qw, qx, qy, qz,
        fdm.get_property_value("velocities/v-north-fps") * FT_TO_M,
        fdm.get_property_value("velocities/v-east-fps") * FT_TO_M,
        fdm.get_property_value("velocities/v-down-fps") * FT_TO_M,
        # Position relative to the initial condition, NED, meters. JSBSim's
        # distance-from-start properties are an approximation (magnitude
        # along lat/lon directions, not a rigorous local-tangent-plane
        # projection) -- good enough since target.c only consumes the "down"
        # component (as a relative barometric altitude).
        fdm.get_property_value("position/distance-from-start-lat-mt"),
        fdm.get_property_value("position/distance-from-start-lon-mt"),
        -(fdm.get_property_value("position/h-sl-ft") - initial_altitude_ft) * FT_TO_M,
    )


# Beyond these the state is a numerical blow-up, not flight: a 3D model's
# snap roll peaks around 25 rad/s. JSBSim's ground friction solver can emit
# 1e5 lbf gear forces for a single step when a light model hits the ground
# on several contacts at once (a hard crash) - the rates explode first.
MAX_SANE_RATE_RAD_S = 50.0
MAX_SANE_SPEED_FPS = 150.0 / FT_TO_M


def state_is_sane(fdm, min_altitude_ft):
    """False once JSBSim's state has gone non-finite, blown up or hit the ground.

    Either way the FDM stops producing usable IMU data (NaNs propagate
    straight into Wingflight's fake gyro/acc via updateState()), so the
    caller re-runs the initial conditions instead of streaming garbage.
    """
    for prop in ("attitude/phi-rad", "attitude/theta-rad", "attitude/psi-rad",
                 "velocities/p-rad_sec", "velocities/q-rad_sec", "velocities/r-rad_sec",
                 "accelerations/n-pilot-x-norm", "accelerations/n-pilot-z-norm",
                 "position/h-sl-ft"):
        if not math.isfinite(fdm.get_property_value(prop)):
            return False
    for prop in ("velocities/p-rad_sec", "velocities/q-rad_sec", "velocities/r-rad_sec"):
        if abs(fdm.get_property_value(prop)) > MAX_SANE_RATE_RAD_S:
            return False
    if fdm.get_property_value("velocities/vt-fps") > MAX_SANE_SPEED_FPS:
        return False
    return fdm.get_property_value("position/h-agl-ft") > min_altitude_ft


class CrashDetector:
    """Detects a crash that doesn't end below ground: the aircraft is resting on
    its nose, back or a wingtip (structure contacts keep it from sinking, so
    state_is_sane() never fires). Requires being near the ground, nearly
    stationary, nosed over (pitch below -30 deg) or rolled past 60 deg, and
    something actually touching the ground, for hold_s - which a hover (nose
    up) or a normal landing never is.

    The contact condition is what a 4D aircraft needs: on reverse thrust it can
    hang nose-down a metre off the ground, slow and pitched -90 deg, and that is
    flying, not a crash.
    """

    def __init__(self, hold_s=2.0, near_ground_ft=5.0, max_speed_fps=10.0):
        self.hold_s = hold_s
        self.near_ground_ft = near_ground_ft
        self.max_speed_fps = max_speed_fps
        self.since = None
        self.wow_props = None

    def reset(self):
        self.since = None

    def _touching(self, fdm):
        # Gear units report under gear/unit[i]/WOW, structure contacts under
        # contact/unit[i]/WOW; collect both once.
        if self.wow_props is None:
            catalog = fdm.query_property_catalog("/WOW")
            self.wow_props = [line.split()[0] for line in catalog.splitlines()
                              if line.strip().endswith("(RW)") or line.strip().endswith("(R)")]
        if not self.wow_props:  # a model with no contacts at all: don't block the old rule
            return True
        return any(fdm.get_property_value(p) for p in self.wow_props)

    def update(self, fdm):
        crashed_pose = (
            fdm.get_property_value("position/h-agl-ft") < self.near_ground_ft
            and fdm.get_property_value("velocities/vt-fps") < self.max_speed_fps
            and (abs(fdm.get_property_value("attitude/phi-deg")) > 60.0
                 or fdm.get_property_value("attitude/theta-deg") < -30.0)
            and self._touching(fdm)
        )
        now = fdm.get_sim_time()
        if not crashed_pose:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= self.hold_s


def _solve_linear(a, b):
    """Gaussian elimination with partial pivoting; None if singular."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            return None
        m[c], m[p] = m[p], m[c]
        for r in range(n):
            if r != c:
                f = m[r][c] / m[c][c]
                for k in range(c, n + 1):
                    m[r][k] -= f * m[c][k]
    return [m[i][n] / m[i][i] for i in range(n)]


def settle_trim(fdm, spinup_s=0.5, iterations=12):
    """Straight-and-level trim that also works for electric motors.

    JSBSim's do_trim() can't settle a brushless_dc_motor's RPM (it reports
    "udot doesn't appear to be trimmable"). Here every evaluation spins the
    motor up in a short free-flight run, then re-runs the same initial
    conditions - prop RPM and actuator positions carry over run_ic() - and
    reads the net forces/moments. Newton on alpha, elevator, throttle,
    aileron and rudder drives body X/Z force (incl. gravity) and the roll,
    pitch and yaw moments to zero, so the motor's torque is trimmed out too.
    Returns (converged, [alpha_deg, elevator, throttle, aileron, rudder]).
    """
    steps = max(1, int(spinup_s / fdm.get_delta_t()))
    weight = fdm.get_property_value("inertia/weight-lbs")
    cbar = fdm.get_property_value("metrics/cbarw-ft")
    span = fdm.get_property_value("metrics/bw-ft")

    def apply(x):
        fdm["ic/alpha-deg"] = x[0]
        fdm["ic/gamma-deg"] = 0.0
        fdm.run_ic()
        fdm["fcs/elevator-cmd-norm"] = x[1]
        fdm["fcs/throttle-cmd-norm"] = x[2]
        fdm["fcs/aileron-cmd-norm"] = x[3]
        fdm["fcs/rudder-cmd-norm"] = x[4]

    def residual(x):
        apply(x)
        for _ in range(steps):
            fdm.run()
        fdm.run_ic()
        theta = math.radians(fdm.get_property_value("attitude/theta-deg"))
        return [
            (fdm.get_property_value("forces/fbx-total-lbs") - weight * math.sin(theta)) / weight,
            (fdm.get_property_value("forces/fbz-total-lbs") + weight * math.cos(theta)) / weight,
            fdm.get_property_value("moments/m-total-lbsft") / (weight * cbar),
            fdm.get_property_value("moments/l-total-lbsft") / (weight * span),
            fdm.get_property_value("moments/n-total-lbsft") / (weight * span),
        ]

    x = [2.0, 0.0, 0.5, 0.0, 0.0]
    delta = [0.5, 0.05, 0.05, 0.05, 0.05]
    lo = [-10.0, -1.0, 0.0, -1.0, -1.0]
    hi = [20.0, 1.0, 1.0, 1.0, 1.0]
    r = residual(x)
    for _ in range(iterations):
        if max(abs(v) for v in r[:2]) < 1e-3 and max(abs(v) for v in r[2:]) < 1e-4:
            break
        jac = [[0.0] * 5 for _ in range(5)]
        for j in range(5):
            xp = list(x)
            xp[j] += delta[j]
            rp = residual(xp)
            for i in range(5):
                jac[i][j] = (rp[i] - r[i]) / delta[j]
        dx = _solve_linear(jac, [-v for v in r])
        if dx is None:
            break
        x = [min(hi[i], max(lo[i], x[i] + dx[i])) for i in range(5)]
        r = residual(x)
    converged = max(abs(v) for v in r[:2]) < 5e-3 and max(abs(v) for v in r[2:]) < 5e-4
    apply(x)
    return converged, x


def apply_initial_conditions(fdm, args, say=print):
    # Geodetic, like GPS, FlightGear and airport data. JSBSim's geocentric
    # latitude differs by up to ~0.19 deg (~21 km north at KSFO).
    fdm["ic/lat-geod-deg"] = args.lat_deg
    # JSBSim's ground is flat at this elevation; match the FlightGear runway so
    # gear contact (and the crash auto-reset) happens where the scenery is.
    fdm["ic/terrain-elevation-ft"] = args.terrain_elevation_ft
    fdm["ic/long-gc-deg"] = args.lon_deg
    fdm["ic/psi-true-deg"] = args.heading_deg
    if args.start == "ground":
        h_agl_ft, theta_deg = profile(args.aircraft, "ground_ic")
        fdm["ic/vc-kts"] = 0.0
        fdm["ic/h-agl-ft"] = h_agl_ft
        fdm["ic/theta-deg"] = theta_deg
    else:
        fdm["ic/h-sl-ft"] = args.altitude_ft
        fdm["ic/vc-kts"] = args.airspeed_kts
        fdm["ic/alpha-deg"] = 0.0
        fdm["ic/gamma-deg"] = 0.0
    fdm.run_ic()

    if not args.no_engine_start:
        # A JSBSim piston model (c172p and friends) boots with the engine cold
        # and stopped, so fcs/throttle-cmd-norm produces exactly zero thrust no
        # matter what Wingflight's M1 output does. -1 means "all engines".
        fdm["propulsion/set-running"] = -1

    if args.start == "ground":
        say("[jsbsim-bridge] ground start: on the runway, engine idle - arm and take off")
        return

    if args.trim:
        try:
            fdm.do_trim(args.trim_mode)
            say(f"[jsbsim-bridge] trimmed (mode {args.trim_mode})")
            return
        except Exception as exc:  # JSBSim raises a plain RuntimeError on failure
            say(f"[jsbsim-bridge] JSBSim trim failed ({exc}); trying settle trim (electric motors) ...")
        converged, x = settle_trim(fdm)
        state = "trimmed" if converged else "WARNING: settle trim did not converge, best effort"
        say(f"[jsbsim-bridge] {state}: alpha {x[0]:.2f} deg, elevator {x[1]:+.3f}, throttle {x[2]:.3f}, "
            f"aileron {x[3]:+.3f}, rudder {x[4]:+.3f}")


def start_gui(fdm, args):
    """The GUI's web server, or an exit with a clear message if its port is taken. Its page only
    watches: here the sticks come from joystick_rc.py. The one to fly with is fly.py's."""
    from sim_gui import model_config  # it uses this module
    config = {
        **model_config(args.aircraft, fdm), "name": args.aircraft, "watch": True,
        "pilot": {"along": args.pilot_along_m, "side": args.pilot_side_m},
    }
    try:
        gui = gui_server.GuiServer(config, {"reset": None, "wind": tuple(WIND_LEVELS)}, port=args.gui_port, sticks=False)
    except OSError as exc:
        sys.exit(f"Could not open the GUI on port {args.gui_port} ({exc}).\n"
                 "Another simulator is probably still running - stop it, or pick another --gui-port.")
    gui.start()
    print(f"[jsbsim-bridge] GUI: open {gui.url} in a browser")
    return gui


def write_flightgear_output_directive(host, port, rate):
    """Write a JSBSim output-directives file streaming to FlightGear's native
    FDM UDP protocol (JSBSim serializes FlightGear's net_fdm struct itself --
    see FGOutputFG in JSBSim). Must be registered via set_output_directive()
    *before* load_model() (JSBSim ignores it if called after).
    """
    xml = (
        '<?xml version="1.0"?>\n'
        f'<output name="{host}" type="FLIGHTGEAR" protocol="UDP" port="{port}" rate="{rate}"/>\n'
    )
    fd, path = tempfile.mkstemp(prefix="jsbsim_fg_output_", suffix=".xml")
    with os.fdopen(fd, "w") as f:
        f.write(xml)
    atexit.register(lambda: os.path.exists(path) and os.unlink(path))
    return path


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1", help="Wingflight SITL host (default: 127.0.0.1)")
    parser.add_argument("--recv-port", type=int, default=9002, help="Port to receive servo_packet on (default: 9002)")
    parser.add_argument("--send-port", type=int, default=9003, help="Port to send fdm_packet to (default: 9003)")
    parser.add_argument("--aircraft", default=DEFAULT_AIRCRAFT,
                        help=f"JSBSim aircraft model name (default: {DEFAULT_AIRCRAFT}, the generic 2 m 3D model in "
                             "models/jsbsim/aircraft; c172p and the other jsbsim-package models also work)")
    parser.add_argument("--rate", type=float, default=120.0, help="Simulation/send rate in Hz (default: 120)")
    parser.add_argument("--substeps", type=int, default=None,
                        help="JSBSim integration steps per --rate cycle (default: 4 for wingflight_3d_2m, else 1)")
    parser.add_argument("--altitude-ft", type=float, default=None,
                        help="Initial altitude, ft MSL (default: per aircraft - 200 for wingflight_3d_2m, 3000 otherwise)")
    parser.add_argument("--airspeed-kts", type=float, default=None,
                        help="Initial calibrated airspeed, kts (default: per aircraft - 40 for wingflight_3d_2m, 90 otherwise)")
    parser.add_argument("--lat-deg", type=float, default=DEFAULT_LAT_DEG,
                        help=f"Initial latitude, deg (default: {DEFAULT_LAT_DEG}, KSFO - FlightGear ships scenery there)")
    parser.add_argument("--lon-deg", type=float, default=DEFAULT_LON_DEG,
                        help=f"Initial longitude, deg (default: {DEFAULT_LON_DEG})")
    parser.add_argument("--heading-deg", type=float, default=DEFAULT_HEADING_DEG,
                        help=f"Initial true heading, deg (default: {DEFAULT_HEADING_DEG}, along KSFO runway 28R)")
    parser.add_argument("--terrain-elevation-ft", type=float, default=13.0,
                        help="Ground elevation JSBSim assumes, ft MSL (default: 13 = KSFO field elevation)")
    parser.add_argument("--start", choices=["air", "ground"], default=None,
                        help="Start airborne at --altitude-ft/--airspeed-kts, or at rest on the runway "
                             "(default: ground for wingflight_3d_2m, air otherwise)")
    parser.add_argument("--trim", action="store_true",
                        help="Trim the aircraft for steady flight at the initial conditions before running (air start only)")
    parser.add_argument("--no-engine-start", action="store_true",
                        help="Leave the engine(s) stopped (by default they are started, otherwise throttle does nothing)")
    parser.add_argument("--trim-mode", type=int, default=1,
                        help="JSBSim trim mode passed to do_trim() (default: 1 = full trim)")
    parser.add_argument("--throttle-motor-index", type=int, default=DEFAULT_THROTTLE_MOTOR_INDEX,
                        choices=[0, 1, 2, 3],
                        help="servo_packet.motor_speed[] index carrying M1/throttle "
                             f"(default: {DEFAULT_THROTTLE_MOTOR_INDEX} = M1)")
    parser.add_argument("--servo-min", type=float, default=1000.0, help="Servo pulse at full negative deflection, us (default: 1000)")
    parser.add_argument("--servo-mid", type=float, default=1500.0, help="Servo pulse at neutral, us (default: 1500)")
    parser.add_argument("--servo-max", type=float, default=2000.0, help="Servo pulse at full positive deflection, us (default: 2000)")
    parser.add_argument("--invert-aileron", action="store_true", help="Flip the aileron command sign (if roll response is backwards)")
    parser.add_argument("--aileron-servos", choices=["opposite", "same"], default="opposite",
                        help="How S1/S2 carry the aileron: opposite (default, Wingflight's default mixer: S2 has "
                             "the opposite sign) or same (both get the same signal, as a real airframe with "
                             "mirrored servos or a Y-lead is set up)")
    parser.add_argument("--gimbal-layout", choices=["linked", "separate"], default=None,
                        help="Motor gimbal aircraft only (wingflight_4d_shock): linked (default, layout A - S1/S2 "
                             "ailerons, S4 moves the rudder and the gimbal yaw, S5 gimbal pitch) or separate "
                             "(layout B - one aileron servo on S1, gimbal yaw on S2, rudder on S4, gimbal "
                             "pitch on S5)")
    parser.add_argument("--invert-elevator", action="store_true", help="Flip the elevator command sign")
    parser.add_argument("--invert-rudder", action="store_true", help="Flip the rudder command sign")
    parser.add_argument("--wind", choices=list(WIND_LEVELS), default="off",
                        help="Wind and gusts: off (default), light (3 m/s), moderate (6 m/s) or strong (9 m/s) "
                             "mean wind down the start heading, with Dryden gusts that scale with it")
    parser.add_argument("--battery-mah", type=float, default=None,
                        help="Flight pack capacity, mAh (default: per aircraft - 5000, 650 for the 3S "
                             "wingflight_4d_shock); voltage drops as it discharges")
    parser.add_argument("--no-battery", action="store_true",
                        help="Motor always sees a full pack (50.4 V on the 12S 3D model), no discharge "
                             "(always the case for non-electric aircraft)")
    parser.add_argument("--imu-noise", type=float, default=1.0,
                        help="Gyro/accelerometer noise and RPM-dependent vibration, as a multiple of the "
                             "built-in level (default: 1; 0 = perfect sensors)")
    parser.add_argument("--baro-noise", type=float, default=1.0,
                        help="Barometer noise, drift and airspeed-dependent static-port error, as a multiple of "
                             "the built-in level (default: 1; 0 = perfect sensor)")
    parser.add_argument("--no-baro", action="store_true",
                        help="Send no baro_packet; SITL then derives a noise-free pressure from the altitude "
                             "above the start point, as it did before baro_packet existed")
    parser.add_argument("--no-fbus-esc", action="store_true",
                        help="Do not emulate the FrSky ESC on SITL's FBUS master port")
    parser.add_argument("--fbus-port", type=int, default=5764,
                        help="SITL TCP port of the UART set to FBUS master (default: 5764 = UART4, SITL's "
                             "config default)")
    parser.add_argument("--fbus-esc-phy-id", type=lambda v: int(v, 0), default=0x0A,
                        help="FBUS physical ID the emulated ESC answers on, 0..26 (default: 0x0A)")
    parser.add_argument("--min-agl-ft", type=float, default=-5.0,
                        help="Reset the FDM when the aircraft drops below this AGL altitude (default: -5)")
    parser.add_argument("--no-auto-reset", action="store_true",
                        help="Keep streaming after a crash/NaN instead of re-running the initial conditions")
    parser.add_argument("--no-realtime", action="store_true", help="Run as fast as possible instead of pacing to wall-clock time")
    parser.add_argument("--status-interval", type=float, default=2.0, help="Seconds between status lines (default: 2)")
    parser.add_argument("--msp-gps", action="store_true",
                        help="Also feed JSBSim's position/velocity to SITL as MSP GPS data (MSP_SET_RAW_GPS) "
                             "over a second MSP TCP port (see --msp-gps-port)")
    parser.add_argument("--msp-gps-port", type=int, default=5762,
                        help="SITL MSP TCP port for the GPS feed (default: 5762 = UART2, SITL's config default; "
                             "must NOT be the port the RC/telemetry client uses - one client per port)")
    parser.add_argument("--msp-gps-rate", type=float, default=5.0, help="GPS feed rate in Hz (default: 5)")
    parser.add_argument("--no-msp-gps-config", action="store_true",
                        help="Do not set the FC's GPS provider to MSP on connect (runtime-only change, never saved)")
    parser.add_argument("--flightgear", action="store_true", help="Also stream state to FlightGear via JSBSim's native FDM UDP output")
    parser.add_argument("--fg-host", default="127.0.0.1", help="FlightGear host (default: 127.0.0.1)")
    parser.add_argument("--fg-port", type=int, default=5550, help="FlightGear --native-fdm UDP port (default: 5550)")
    parser.add_argument("--fg-rate", type=float, default=60.0, help="FlightGear output rate in Hz (default: 60)")
    parser.add_argument("--gui", action="store_true",
                        help="Serve the flying field (gui/) to a web browser, to watch. To fly in it: fly.py")
    parser.add_argument("--gui-port", type=int, default=gui_server.DEFAULT_PORT,
                        help=f"GUI HTTP port on 127.0.0.1 (default: {gui_server.DEFAULT_PORT})")
    parser.add_argument("--pilot-along-m", type=float, default=0.0,
                        help="GUI: RC pilot position along the start heading, m from the start point (default: 0)")
    parser.add_argument("--pilot-side-m", type=float, default=15.0,
                        help="GUI: RC pilot position to the right of it, m (default: 15, negative = left)")
    parser.add_argument("--print-profile", action="store_true",
                        help="Print the resolved aircraft profile as JSON and exit. sitl/launch.ps1 uses this "
                             "instead of keeping its own copy of the per-aircraft defaults in PowerShell.")
    parser.add_argument("--fg-aircraft", default=None,
                        help="FlightGear aircraft shown in the printed fgfs command (visual only; default: "
                             "the aircraft profile's visual - Edge540RC or EDFJetRC - else the JSBSim aircraft name)")
    args = parser.parse_args(argv)

    default_alt, default_kts = profile(args.aircraft, "ic")
    if args.altitude_ft is None:
        args.altitude_ft = default_alt
    if args.airspeed_kts is None:
        args.airspeed_kts = default_kts
    if args.fg_aircraft is None:
        args.fg_aircraft = profile(args.aircraft, "fg") or args.aircraft
    if args.start is None:
        args.start = profile(args.aircraft, "start")
    if args.substeps is None:
        args.substeps = profile(args.aircraft, "substeps")
    args.substeps = max(1, args.substeps)
    args.battery_cells = profile(args.aircraft, "cells")
    if args.battery_cells is None:
        args.no_battery = True
    if args.battery_mah is None:
        args.battery_mah = profile(args.aircraft, "battery_mah")
    args.tvc = profile(args.aircraft, "tvc")
    args.flaps = profile(args.aircraft, "flaps")
    args.bidir = profile(args.aircraft, "bidir")
    default_gimbal = profile(args.aircraft, "gimbal")
    if args.gimbal_layout is not None and default_gimbal is None:
        parser.error(f"--gimbal-layout: {args.aircraft} has no motor gimbal")
    args.gimbal = args.gimbal_layout or default_gimbal
    args.motor_poles = profile(args.aircraft, "poles")

    if args.print_profile:
        import json
        print(json.dumps({
            "aircraft": args.aircraft,
            "altitude_ft": args.altitude_ft,
            "airspeed_kts": args.airspeed_kts,
            "start": args.start,
            "substeps": args.substeps,
            "cells": args.battery_cells,
            "tvc": args.tvc,
            "flaps": args.flaps,
            "gimbal": args.gimbal,
            "bidir": args.bidir,
            "battery_mah": args.battery_mah,
            "poles": args.motor_poles,
            "fg_aircraft": args.fg_aircraft,
            "fg_package": profile(args.aircraft, "fg_package"),
            "fg_probe": profile(args.aircraft, "fg_probe"),
        }))
        raise SystemExit(0)

    args.aileron_sign = -1.0 if args.invert_aileron else 1.0
    args.elevator_sign = -1.0 if args.invert_elevator else 1.0
    args.rudder_sign = -1.0 if args.invert_rudder else 1.0
    args.throttle_index = args.throttle_motor_index
    return args


def main():
    args = parse_args()
    dt = 1.0 / args.rate

    # Launcher scripts redirect this process's stdout to a log file; without
    # line buffering nothing shows up there until the process exits, which
    # makes "is the bridge alive?" impossible to answer while it runs.
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass

    # Stop-Process/SIGTERM should unwind through the same path as Ctrl+C so the
    # temp output-directive file is cleaned up and the sockets are closed.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    fdm = jsbsim.FGFDMExec(None)
    fdm.set_dt(dt / args.substeps)

    if args.flightgear:
        directive_path = write_flightgear_output_directive(args.fg_host, args.fg_port, args.fg_rate)
        fdm.set_output_directive(directive_path)
        print(
            f"[jsbsim-bridge] FlightGear output enabled -> {args.fg_host}:{args.fg_port} "
            f"@ {args.fg_rate}Hz. Launch FlightGear with:\n"
            f"  fgfs --aircraft={args.fg_aircraft} --fdm=null "
            f"--native-fdm=socket,in,{int(args.fg_rate)},,{args.fg_port},udp "
            f"--lat={args.lat_deg} --lon={args.lon_deg} "
            f"--altitude={args.terrain_elevation_ft if args.start == 'ground' else args.altitude_ft} "
            f"--timeofday=noon --disable-real-weather-fetch --disable-clouds3d"
        )

    if os.path.isfile(os.path.join(REPO_AIRCRAFT_DIR, args.aircraft, args.aircraft + ".xml")):
        # Engine/prop files live in the model's own Engines/ folder, which
        # JSBSim searches next to the aircraft - only the aircraft path changes.
        fdm.set_aircraft_path(REPO_AIRCRAFT_DIR)
    if not fdm.load_model(args.aircraft):
        sys.exit(f"Failed to load JSBSim aircraft model '{args.aircraft}'")

    apply_initial_conditions(fdm, args)
    initial_altitude_ft = fdm.get_property_value("position/h-sl-ft")

    recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    recv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        recv_sock.bind((args.host, args.recv_port))
    except OSError as exc:
        sys.exit(
            f"Could not bind UDP {args.host}:{args.recv_port} ({exc}).\n"
            "Another jsbsim_bridge.py is probably still running - stop it first."
        )
    recv_sock.setblocking(False)

    send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    send_addr = (args.host, args.send_port)

    scale = SurfaceScaler(args.servo_min, args.servo_mid, args.servo_max)
    state = ActuatorState((S_FLAP_LEFT, S_FLAP_RIGHT) if args.flaps else ())
    environment = Environment(fdm, args)
    imu_noise = ImuNoise(args.imu_noise, profile(args.aircraft, 'rpm_ref'))
    barometer = None if args.no_baro else Barometer(args.baro_noise)

    # The ESC only exists where the Battery model does: an electric motor.
    esc_model = fbus_esc = None
    if args.battery_cells is not None:
        esc_model = EscModel(environment.battery, args.battery_cells, args.motor_poles)
        esc_model.reset(fdm)
        if not args.no_fbus_esc:
            fbus_esc = FbusEscSensor(args.host, args.fbus_port, args.fbus_esc_phy_id)
            fbus_esc.publish(esc_model)
            fbus_esc.start()

    gps_feeder = None
    if args.msp_gps:
        gps_feeder = MspGpsFeeder(args.host, args.msp_gps_port, args.msp_gps_rate,
                                  set_provider=not args.no_msp_gps_config)
        print(f"[jsbsim-bridge] MSP GPS feed enabled -> {args.host}:{args.msp_gps_port} @ {args.msp_gps_rate}Hz")

    gui = start_gui(fdm, args) if args.gui else None
    if gui is not None:
        from sim_gui import FieldFrame, model_state  # they use this module
        gui_frame = FieldFrame(args.lat_deg, args.lon_deg, args.heading_deg)

    print(f"[jsbsim-bridge] aircraft={args.aircraft} rate={args.rate}Hz x{args.substeps} substeps "
          f"recv={args.host}:{args.recv_port} send={args.host}:{args.send_port} "
          f"throttle=motor_speed[{args.throttle_index}] "
          f"ic=({args.lat_deg},{args.lon_deg}) hdg {args.heading_deg:.1f} "
          + (f"on the ground" if args.start == "ground" else f"{args.altitude_ft:.0f}ft {args.airspeed_kts:.0f}kts")
          + f" wind={args.wind} battery={environment.battery_text()} imu-noise={args.imu_noise:g}"
          + (" baro=off" if barometer is None else f" baro-noise={args.baro_noise:g}")
          + (f" fbus-esc={args.host}:{args.fbus_port}" if fbus_esc else " fbus-esc=off"))
    print("[jsbsim-bridge] waiting for Wingflight servo_packet updates (idle defaults until then)...")

    next_status = time.monotonic() + args.status_interval
    next_step_wall = time.monotonic()
    packets_received = 0
    last_packet_wall = -math.inf
    resets = 0
    reset_reason = ""
    crash_detector = CrashDetector()
    # One-shot, and only once some packets have arrived: before that S5/S6 are
    # at their idle default, not something SITL actually sent.
    aux_warned = [not (args.tvc or args.flaps)]
    aux_what = "a motor gimbal" if args.gimbal else "a thrust-vectoring nozzle" if args.tvc else "flaps"
    aileron_check = AileronWiringCheck(args.aileron_servos, args.gimbal)
    try:
        while True:
            if drain_actuator_updates(recv_sock, state):
                packets_received += 1
                last_packet_wall = time.monotonic()
                aileron_check.update(state)
                if packets_received == 240:  # ~2 s in, well past the first frames
                    warn_if_aux_channels_missing(state, aux_warned, aux_what)
            environment.update(apply_actuators(fdm, state, scale, args), dt)
            for _ in range(args.substeps):
                fdm.run()
            if esc_model is not None:
                esc_model.update(fdm, dt)
                if fbus_esc is not None:
                    fbus_esc.publish(esc_model)

            reset_requested = False
            for command, value in (gui.take_commands() if gui is not None else ()):
                if command == "reset":
                    reset_requested = True
                elif command == "wind":
                    environment.set_wind_level(value)
                    print(f"[jsbsim-bridge] GUI: wind {value}")

            crashed = crash_detector.update(fdm)
            sane = state_is_sane(fdm, args.min_agl_ft)
            if crashed or reset_requested or not sane:
                if not sane:
                    reason, reset_reason = "FDM state invalid (crashed or non-finite)", "crash"
                elif crashed:
                    reason, reset_reason = "crashed (resting nosed over / inverted)", "crash"
                else:
                    reason, reset_reason = "reset from the GUI", "user"
                if args.no_auto_reset and reset_reason == "crash":
                    print(f"[jsbsim-bridge] {reason} and --no-auto-reset given - stopping.")
                    break
                resets += 1
                print(f"[jsbsim-bridge] {reason} - re-running initial conditions (reset #{resets})")
                apply_initial_conditions(fdm, args)
                environment.reset()
                crash_detector.reset()
                if esc_model is not None:
                    esc_model.reset(fdm)

            # Baro first: SITL falls back to a pressure derived from the
            # fdm_packet until it has seen a baro_packet, and the fake baro
            # latches whatever it gets first as its calibration sample.
            if barometer is not None:
                send_sock.sendto(build_baro_packet(fdm, barometer, dt), send_addr)
            send_sock.sendto(build_fdm_packet(fdm, initial_altitude_ft, imu_noise), send_addr)

            now = time.monotonic()
            if gui is not None:
                gui.publish({
                    "t": round(fdm.get_sim_time(), 4), "craft": args.aircraft,
                    **model_state(fdm, gui_frame, environment, state.motor_speed[args.throttle_index], args),
                    "fc": "ok" if now - last_packet_wall < 0.5 else "off", "resets": resets, "why": reset_reason})
            if gps_feeder is not None:
                gps_feeder.update(fdm, now)
            if now >= next_status:
                print(
                    f"[jsbsim-bridge] t={fdm.get_sim_time():7.2f}s "
                    f"alt={fdm.get_property_value('position/h-sl-ft'):7.1f}ft "
                    f"ias={fdm.get_property_value('velocities/vc-kts'):5.1f}kts "
                    f"thr={state.motor_speed[args.throttle_index]:.2f} "
                    f"ail={fdm.get_property_value('fcs/aileron-cmd-norm'):+.2f} "
                    f"ele={fdm.get_property_value('fcs/elevator-cmd-norm'):+.2f} "
                    f"rud={fdm.get_property_value('fcs/rudder-cmd-norm'):+.2f} "
                    f"packets_rx={packets_received} "
                    # Keep new fields after packets_rx: tests/sitl-rc-check.ps1 parses the ones before.
                    f"bat={environment.battery_text()} "
                    f"{max(0.0, fdm.get_property_value('propulsion/engine/current-amperes')):.0f}A"
                    # Nozzle angles, not commands: these are what the thrust
                    # vector actually did, so a centred nozzle here with the
                    # sticks moving means the FC isn't driving S5/S6 (the
                    # THRUST_VECTOR feature or the BOXTHRUSTVECTOR switch).
                    + (f" noz={math.degrees(fdm.get_property_value('propulsion/engine/pitch-angle-rad')):+.0f}/"
                       f"{math.degrees(fdm.get_property_value('propulsion/engine/yaw-angle-rad')):+.0f}deg"
                       if args.tvc and not args.gimbal else "")
                    # The gimbal's mechanical tilt (+ = thrust axis up / right),
                    # not the thruster angle, which gains 180 deg in reverse.
                    + (f" gim={math.degrees(fdm.get_property_value('fcs/gimbal-pitch-rad')):+.0f}/"
                       f"{math.degrees(fdm.get_property_value('fcs/gimbal-yaw-rad')):+.0f}deg"
                       if args.gimbal else "")
                    # The ESC's direction latch and the signed prop speed: a
                    # reversal shows as dir flipping only once rpm is near 0.
                    + (f" dir={fdm.get_property_value('fcs/esc-dir'):+.0f} "
                       f"rpm={fdm.get_property_value('fcs/prop-rpm-signed'):+.0f}"
                       if args.bidir else "")
                    # Flap position, not command: this is where the actuator
                    # actually is, so a slew still in progress is visible.
                    + (f" flap={fdm.get_property_value('fcs/flap-pos-deg'):.0f}deg"
                       if args.flaps else "")
                    # What the ESC reports, and how many times the FC's FBUS
                    # master has asked: 0 polls with the link up means the
                    # master hasn't found this ESC in its sensor scan.
                    + (f" esc={esc_model.text()}" if esc_model is not None else "")
                    + (f" fbus={'up' if fbus_esc.connected else 'down'}/{fbus_esc.polls}polls"
                       if fbus_esc is not None else "")
                )
                if packets_received == 0:
                    print("[jsbsim-bridge]   (no servo_packet received yet - is wingflight_SITL.elf running?)")
                next_status = now + args.status_interval

            if not args.no_realtime:
                next_step_wall += dt
                sleep_for = next_step_wall - time.monotonic()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                else:
                    next_step_wall = time.monotonic()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        recv_sock.close()
        send_sock.close()
        if gui is not None:
            gui.stop()
        if fbus_esc is not None:
            fbus_esc.stop()
        if gps_feeder is not None and gps_feeder.sock is not None:
            try:
                gps_feeder.sock.close()
            except OSError:
                pass
        print("\n[jsbsim-bridge] stopped")


if __name__ == "__main__":
    main()
