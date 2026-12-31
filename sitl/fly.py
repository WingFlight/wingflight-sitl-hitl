#!/usr/bin/env python3
"""
Fly a model aircraft by hand: the Wingflight SITL and a JSBSim model in real time, with an RC
flying field in the browser.

    python sitl/fly.py [wingflight_SITL.elf] [--aircraft wingflight_edf_jet]

Opens http://127.0.0.1:5770/ - the page shows the field and reads the sticks: a radio or
gamepad on USB, or the keyboard. It changes to another aircraft and opens the Configurator
(web_configurator.py; another one connects to tcp://127.0.0.1:5763). Through a wireless USB
dongle the radio gets the aircraft's telemetry (radio_link.py). "Save and Reboot" works: the
SITL is started again on the same configuration, which stays in the run directory
(work/fly/<aircraft>/) between flights.

The model, its battery, wind and sensors are jsbsim_bridge.py's: 480 Hz physics, 120 Hz to
the firmware, which runs freely beside it. FlightGear, log replay and other tools' sticks are
that bridge's business (launch.ps1); this program is for flying.
"""
import argparse
import math
import os
import socket
import struct
import sys
import time
import webbrowser
import xml.etree.ElementTree as ElementTree

import jsbsim

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import firmware as fw_                                        # noqa: E402
import jsbsim_bridge as jb                                    # noqa: E402
import radio_link                                             # noqa: E402
from apply_preset import read_preset                          # noqa: E402
from firmware import Firmware, MspStream, raise_priority, uart_port   # noqa: E402
from gui_server import DEFAULT_PORT, GuiServer                # noqa: E402
from sim_gui import FieldFrame, model_config, model_state     # noqa: E402
from web_configurator import SOURCE as CONFIGURATOR, WebConfigurator   # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORK = os.path.join(ROOT, "work", "fly")
PRESETS = os.path.join(ROOT, "models", "presets")

RATE = 120                    # sensor packets per second, as jsbsim_bridge.py
DT = 1.0 / RATE
STATUS_EVERY = RATE // 10
MAX_LAG = 0.1                 # s behind the wall clock before the flight just runs late
INPUT_TIMEOUT = 0.5           # s without a stick message: the page is hidden or closed
CRASH_TIME = 2.0              # s the wreck is shown before it is back at the start
AUTO_CRASH_TIME = 1.0         # the same with auto-arm: the pilot wants to fly again
NOT_AGAIN = ("aircraft", "defaults", "reboot")     # resets that auto-arm leaves to the pilot
STANDING = 1.5                # m/s on the wheels: slower than this it is parked, not flying

HARD_LANDING = 4.0            # m/s into the ground, wheels first: a crash
STRUCTURE_LIMIT = 2.0         # m/s into the ground, any other part first
SCRAPE_LIMIT = 8.0            # m/s along the ground with nose or fin

# The channels after the sticks, and what the firmware's modes on them are
ARM, ANGLE, ATT_HOLD, MANUAL, THRUST_VECTOR, TV_HOLD = 0, 1, 6, 59, 63, 64
POSITIONS_US = (1000, 1500, 2000)
RANGES = ((900, 1300), (1300, 1700), (1700, 2100))
# Damped is what the firmware flies without any mode
MODES = (("Level", (ANGLE,)), ("Damped", ()), ("Hold", (ATT_HOLD,)))
GYRO = dict(name="Gyro", positions=(("On", ()), ("Off", (MANUAL,))))

# What to fly. kind: the page's group. foam: how much harder it may touch down.
AIRCRAFT = {
    "wingflight_edf_jet": dict(
        name="EDF jet", craft_name="EDF jet TVC", kind="jet", size="1.15 m", preset="edf_jet_tvc.txt",
        extra=dict(name="Nozzle", start=1, positions=(
            ("Fixed", ()), ("Vector", (THRUST_VECTOR,)), ("Vector + hold", (THRUST_VECTOR, TV_HOLD)))),
        about="90 mm fan with a thrust-vectoring nozzle, 6S, 3.2 kg. Needs speed: keep the nose low after "
              "take-off. The nozzle still steers when the surfaces have nothing left to work with."),
    "wingflight_3d_2m": dict(
        name="3D plane", craft_name="3D plane 2m", kind="propeller", size="2 m", extra=GYRO,
        about="Aerobatic, 12S, 6.5 kg. Far more thrust than weight: hovers on its propeller. Big and steady, "
              "a good one to start with."),
    "wingflight_stol_1m6": dict(
        name="STOL bush plane", craft_name="STOL 1m6", kind="propeller", size="1.6 m", preset="stol_flaps.txt",
        extra=dict(name="Flaps", start=0, positions=(("Up", ()), ("Half", ()), ("Full", ()))),
        about="High wing with slotted flaps, 6S, 2.8 kg. Slow and good-natured. Flaps down: it leaves the "
              "ground and stops within a few metres."),
    "wingflight_4d_shock": dict(
        name="4D shockflyer", craft_name="4D shockflyer", kind="propeller", size="1 m", preset="shockflyer_4d.txt",
        extra=GYRO, foam=2.0,
        about="Flat foam, 3S, 320 g, the motor on a gimbal and in both directions: throttle in the middle is off, "
              "below it pushes backwards. The hardest one."),
}
ALIASES = {"jet": "wingflight_edf_jet", "3d": "wingflight_3d_2m", "stol": "wingflight_stol_1m6",
           "4d": "wingflight_4d_shock"}


def channels(axes, switches, hold=False):
    """The page's sticks as RC channels (AETR1234, us). Sticks: + is roll right, nose down
    (stick forward), nose right, throttle up. hold: the last channel, which takes the gyro's
    hands off the controls while the clock stands still."""
    roll, pitch, yaw, throttle = (int(round(1500 + 500 * v)) for v in axes)
    arm, mode, extra = switches[:3]
    return (roll, pitch, throttle, yaw, 2000 if arm else 1000, POSITIONS_US[mode], POSITIONS_US[extra],
            2000 if hold else 1000)


def commands_for(setup, cfg, extra=()):
    """The CLI commands of an aircraft's first configuration."""
    preset = read_preset(os.path.join(PRESETS, setup["preset"])) if setup.get("preset") else []
    # the presets' own switches move to this program's channels: flaps from AUX1 to AUX3
    commands = [c.replace(" AUX1 ", " AUX3 ") for c in preset if c != "save" and not c.startswith("aux ")]
    commands += ["feature -RX_SERIAL", "feature RX_MSP", "feature GPS", "map AETR1234",
                 # as the Configurator would leave it: calibrated (the model's sensor has no offset), named
                 "set acc_calibration = 0,0,0,1", "set name = %s" % setup["craft_name"],
                 "set motor_poles = %s" % ",".join(["%d" % cfg.motor_poles] * 4),
                 "set battery_cell_count = %d,0,0,0,0,0" % cfg.battery_cells,
                 "set bat_capacity = %d,0,0,0,0,0" % cfg.battery_mah]
    aux = [(ARM, 0, (1700, 2100))]
    for channel, positions in ((1, MODES), (2, setup["extra"]["positions"])):
        aux += [(box, channel, r) for (_, boxes), r in zip(positions, RANGES) for box in boxes]
    aux += [(MANUAL, 3, (1700, 2100))]
    commands += ["aux %d %d %d %d %d 0 0" % (i, box, channel, lo, hi)
                 for i, (box, channel, (lo, hi)) in enumerate(aux)]
    return commands + list(extra)


class Contacts:
    """The model's points that touch the ground, and how hard each one does."""
    NAMES = {"NOSE": "The nose", "FIN_TOP": "The fin", "LEFT_WINGTIP": "The left wing", "RIGHT_WINGTIP": "The right wing",
             "TAIL_BOTTOM": "The tail"}

    def __init__(self, fdm, aircraft, foam):
        self.fdm, self.foam = fdm, foam
        tree = ElementTree.parse(os.path.join(jb.REPO_AIRCRAFT_DIR, aircraft, aircraft + ".xml"))
        cg = [fdm.get_property_value("inertia/cg-%s-in" % a) * 0.0254 for a in "xyz"]
        self.points = []             # name, wheel, body position (forward, right, down), its WOW property
        for i, c in enumerate(tree.find("ground_reactions").findall("contact")):
            x, y, z = (float(c.find("location").find(a).text) for a in "xyz")
            wheel = c.get("type") == "BOGEY"
            self.points.append((c.get("name"), wheel, (cg[0] - x, y - cg[1], cg[2] - z),
                                "%s/unit[%d]/WOW" % ("gear" if wheel else "contact", i)))
        self.near = 1.5 * fdm.get_property_value("metrics/bw-ft")
        self.reset()

    def reset(self):
        self.down = [True] * len(self.points)        # it starts standing: that is no impact
        self.sink = [0.0] * len(self.points)

    def update(self):
        """Once per cycle -> why it is a crash, or None."""
        get = self.fdm.get_property_value
        if get("position/h-agl-ft") > self.near:
            self.down = [False] * len(self.points)
            self.sink = [0.0] * len(self.points)
            return None
        phi, theta = get("attitude/phi-rad"), get("attitude/theta-rad")
        p, q, r = (get("velocities/%s-rad_sec" % a) for a in "pqr")
        row = (-math.sin(theta), math.sin(phi) * math.cos(theta), math.cos(phi) * math.cos(theta))
        v_down = get("velocities/v-down-fps") * jb.FT_TO_M
        along = get("velocities/vg-fps") * jb.FT_TO_M
        why = None
        for i, (name, wheel, (x, y, z), wow) in enumerate(self.points):
            down = bool(get(wow))
            if down and not self.down[i]:
                sink = self.sink[i]                  # of the cycle before: this one has braked it already
                if wheel:
                    if sink > HARD_LANDING * self.foam:
                        why = "Hard landing, %.1f m/s" % sink
                elif sink > STRUCTURE_LIMIT * self.foam or (
                        name in ("NOSE", "FIN_TOP") and along > SCRAPE_LIMIT * self.foam):
                    why = "%s hit the ground, %.1f m/s" % (self.NAMES.get(name, name), math.hypot(sink, along))
            self.down[i] = down
            self.sink[i] = v_down + row[0] * (q * z - r * y) + row[1] * (r * x - p * z) + row[2] * (p * y - q * x)
        return why


class Craft:
    """One aircraft ready to fly: its model, what the model lacks, and its firmware."""

    def __init__(self, name, setup, elf, a, extra=()):
        self.name, self.title, self.setup = name, setup["name"], setup
        self.cfg = cfg = jb.parse_args(["--aircraft", name, "--wind", a.wind])
        self.fdm = fdm = jsbsim.FGFDMExec(None)
        fdm.set_debug_level(0)
        fdm.set_dt(DT / cfg.substeps)
        fdm.set_aircraft_path(jb.REPO_AIRCRAFT_DIR)
        if not fdm.load_model(name):
            raise RuntimeError("JSBSim could not load %s" % name)
        jb.apply_initial_conditions(fdm, cfg, say=lambda _: None)
        self.initial_altitude_ft = fdm.get_property_value("position/h-sl-ft")
        self.environment = jb.Environment(fdm, cfg)
        self.scale = jb.SurfaceScaler()
        self.imu_noise = jb.ImuNoise(1.0, jb.profile(name, "rpm_ref"))
        self.barometer = jb.Barometer(1.0)
        self.esc = jb.EscModel(self.environment.battery, cfg.battery_cells, cfg.motor_poles)
        self.esc.reset(fdm)
        self.fbus = jb.FbusEscSensor(fw_.HOST, uart_port(fw_.FBUS_UART), cfg.fbus_esc_phy_id, say=lambda _: None)
        self.fbus.publish(self.esc)
        self.fbus.start()
        self.contacts = Contacts(fdm, name, setup.get("foam", 1.0))
        self.resting = jb.CrashDetector()
        rundir = os.path.abspath(os.path.join(a.dir, name))
        os.makedirs(rundir, exist_ok=True)
        self.fw = Firmware(elf, rundir, commands_for(setup, cfg, extra))
        # it is off with the stick here: all the way back, or in the middle with a motor both ways
        self.idle = 0.0 if cfg.bidir else -1.0
        self.reset()

    def reset(self):
        jb.apply_initial_conditions(self.fdm, self.cfg, say=lambda _: None)
        self.environment.reset()
        self.esc.reset(self.fdm)
        self.contacts.reset()
        self.resting.reset()
        self.actuators = jb.ActuatorState((jb.S_FLAP_LEFT, jb.S_FLAP_RIGHT) if self.cfg.flaps else ())

    def close(self):
        self.fbus.stop()


class Simulator:
    """One aircraft on the field: the model, what drives it, crashes and resets."""

    def __init__(self, craft, radio=None):
        self.link = radio or radio_link.RadioLink()
        self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.out.bind((fw_.HOST, craft.cfg.recv_port))
        self.out.setblocking(False)
        self.sensors = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.frame = FieldFrame(craft.cfg.lat_deg, craft.cfg.lon_deg, craft.cfg.heading_deg)
        self.wind_level = craft.cfg.wind
        self.take(craft)
        self.n = 0                       # cycles sent to the firmware, never set back: its clock
        self.flown = 0                   # cycles the model flew
        self.placed = 0                  # and at the last reset
        self.axes, self.switches = self.at_rest, (0, 0, self.first_extra, 0)
        self.resets, self.reset_why = 0, None
        self.crash = None                # (reason, time)
        self.must_disarm = False         # after a reset, until the arm switch was off
        self.throttle_first = False      # after auto-arm, until the throttle was closed once
        self.again = False               # the last reset was one that auto-arm flies on from
        self.rearm = None                # and how far it is: "off", "arm", None: done
        self.replies = MspStream()
        self.status = None               # (armed, blocker names), once the firmware said so

    def take(self, craft):
        self.craft, self.fdm, self.fw = craft, craft.fdm, craft.fw
        self.at_rest = (0.0, 0.0, 0.0, craft.idle)
        self.first_extra = craft.setup["extra"].get("start", 0)

    def change(self, craft):
        """Another aircraft on the field, in the same wind."""
        self.craft.close()
        self.take(craft)
        self.link.firmware_gone()
        self.replies, self.status = MspStream(), None
        self.axes, self.switches = self.at_rest, (0, self.switches[1], self.first_extra, self.switches[3])
        self.set_wind(self.wind_level)
        self.reset("aircraft")

    @property
    def t(self):
        return self.n * DT

    def set_wind(self, level):
        self.wind_level = level
        self.craft.environment.set_wind_level(level)

    @property
    def parked(self):
        """On its wheels and not rolling: nothing happens to it without a pilot. Or just put on
        the field, and still settling on them."""
        get = self.fdm.get_property_value
        return self.flown - self.placed < RATE or (
            any(get("gear/unit[%d]/WOW" % i) for i in range(3))
            and get("velocities/vt-fps") * jb.FT_TO_M < STANDING + jb.WIND_LEVELS[self.wind_level]
            and get("velocities/vg-fps") * jb.FT_TO_M < STANDING)

    def reset(self, why):
        self.craft.reset()
        self.placed = self.flown
        self.crash = None
        self.must_disarm = True
        self.again = bool(self.switches[3]) and why not in NOT_AGAIN
        self.rearm = "off" if self.again and self.switches[0] else None
        self.throttle_first = self.rearm is not None
        self.resets += 1
        self.reset_why = why

    def rebooted(self):
        """The firmware starts over: its replies and its switch history with it."""
        jb.drain_actuator_updates(self.out, self.craft.actuators)
        self.link.firmware_gone()
        self.replies = MspStream()
        self.status = None
        self.craft.actuators = jb.ActuatorState()
        if not self.parked:
            self.reset("reboot")
        self.must_disarm = True
        self.rearm = None

    def set_input(self, axes, switches):
        self.axes, self.switches = axes, switches
        if not switches[0]:
            self.must_disarm = False
        if not switches[0] or not switches[3]:
            self.rearm = None            # the arm switch and auto-arm itself both call it off
        if self.throttle_closed or not switches[0]:
            self.throttle_first = False

    @property
    def throttle_closed(self):
        return abs(self.axes[3]) < 0.08 if self.craft.cfg.bidir else self.axes[3] < -0.9

    def nobody(self):
        """No sticks arrive and it stands on the ground: disarmed, until a pilot arms it."""
        self.must_disarm = self.must_disarm or bool(self.switches[0])
        self.rearm = None
        self.axes, self.switches = self.at_rest, (0, *self.switches[1:])

    def rc(self, paused):
        axes, switches = self.axes, self.switches
        if self.must_disarm or self.crash:
            # as a pilot would: everything off before it is picked up
            axes, switches = self.at_rest, (0, *switches[1:])
        elif self.rearm or self.throttle_first:
            axes = (*axes[:3], self.craft.idle)
        elif paused:
            axes = (0.0, 0.0, 0.0, axes[3])
        return channels(axes, switches, hold=paused)

    def arm_again(self):
        """Auto-arm, on every status of the firmware: the switch off, on again once nothing
        blocks arming. The pilot's own switch stays where it is."""
        armed, blockers = self.status
        if self.rearm == "off" and not armed and not blockers:
            self.rearm, self.must_disarm = "arm", False
        elif self.rearm == "arm" and armed:
            self.rearm = None
        elif self.rearm == "arm" and blockers:
            self.rearm, self.must_disarm = "off", True       # refused: the firmware wants the switch off first

    def step(self, paused=False):
        """One cycle. Paused, the firmware goes on: it has no way to stop its clock. It sees the
        aircraft hanging still, and the sticks in the middle."""
        rc = self.rc(paused)
        if self.n % 2 == 0:
            self.fw.send(fw_.MSP_SET_RAW_RC, struct.pack("<8H", *rc))
        if self.fw.radio:                # with a radio the firmware takes these, and not those over MSP
            self.link.exchange(self.fw.radio, rc, DT, self.n % STATUS_EVERY == 0)
        if self.n % STATUS_EVERY == 0:
            self.fw.send(fw_.MSP_STATUS)
        for cmd, payload in self.replies.feed(self.fw.receive()):
            self.reply(cmd, payload)
        craft = self.craft
        jb.drain_actuator_updates(self.out, craft.actuators)
        if not paused:
            self.advance()
        self.n += 1
        clock = struct.pack("<d", self.t)            # the model's own stands still in between
        still = paused or self.crash
        baro = jb.build_baro_packet(self.fdm, craft.barometer, DT)
        fdm = jb.build_fdm_packet(self.fdm, craft.initial_altitude_ft, craft.imu_noise)
        if still:
            fdm = self.at_a_standstill(fdm, level=bool(self.crash))
        address = (fw_.HOST, craft.cfg.send_port)
        self.sensors.sendto(clock + baro[8:], address)
        self.sensors.sendto(clock + fdm[8:], address)
        if not still and self.fw.gps:
            self.fw.gps.update(self.fdm, time.monotonic())

    @staticmethod
    def at_a_standstill(packet, level):
        """The sensors of an aircraft that does not move. A wreck counts as level: the firmware
        should not start the next flight with what it did against the tumbling."""
        v = list(struct.unpack(jb.FDM_PACKET_FMT, packet))
        if level:
            v[7:11] = 1.0, 0.0, 0.0, 0.0
        w, x, y, z = v[7:11]
        v[1:4] = 0.0, 0.0, 0.0
        v[4:7] = (-jb.G_MPS2 * 2.0 * (x * z - w * y), -jb.G_MPS2 * 2.0 * (y * z + w * x),
                  -jb.G_MPS2 * (1.0 - 2.0 * (x * x + y * y)))
        v[11:14] = 0.0, 0.0, 0.0
        return struct.pack(jb.FDM_PACKET_FMT, *v)

    def advance(self):
        """The model, one cycle further: the flight itself or the wreck."""
        craft, fdm = self.craft, self.fdm
        if self.crash:
            craft.actuators = jb.ActuatorState()     # the motor is off, the rudders are let go
        craft.environment.update(jb.apply_actuators(fdm, craft.actuators, craft.scale, craft.cfg), DT)
        for _ in range(craft.cfg.substeps):
            fdm.run()
        self.flown += 1
        craft.esc.update(fdm, DT)
        craft.fbus.publish(craft.esc)
        if not jb.state_is_sane(fdm, craft.cfg.min_agl_ft):
            # so hard that the ground's forces break the model: over at once
            self.reset(self.crash[0] if self.crash else "Hit the ground")
        elif self.crash:
            if self.t - self.crash[1] > (AUTO_CRASH_TIME if self.switches[3] else CRASH_TIME):
                self.reset(self.crash[0])
        else:
            why = craft.contacts.update() or ("Nosed over" if craft.resting.update(fdm) else None)
            if why:
                self.crash = (why, self.t)
                self.rearm = None

    def reply(self, cmd, payload):
        if cmd != fw_.MSP_STATUS or len(payload) < 21:
            return
        modes = struct.unpack_from("<I", payload, 6)[0]
        flags = struct.unpack_from("<I", payload, 17)[0]
        names = fw_.ARMING_FLAG_NAMES
        self.status = (modes & 1, [names[b] if b < len(names) else str(b) for b in range(32) if flags >> b & 1])
        if self.rearm and not self.crash:
            self.arm_again()

    def state(self, fc, speed, paused):
        """One state for the page."""
        armed, blockers = self.status or (0, None)      # None: the firmware has not said yet
        craft = self.craft
        return {
            "t": round(self.flown * DT, 4), "craft": craft.name,
            **model_state(self.fdm, self.frame, craft.environment, craft.actuators.motor_speed[craft.cfg.throttle_index],
                          craft.cfg),
            "fc": fc, "armed": bool(armed), "blockers": blockers, "disarmFirst": self.must_disarm,
            "throttleFirst": self.throttle_first,
            "crash": self.crash[0] if self.crash else None,
            "resets": self.resets, "why": self.reset_why, "again": self.again, "rearming": self.rearm is not None,
            "speed": round(speed, 2), "paused": paused,
        }


class Hangar:
    """The aircraft the page can choose from."""

    def __init__(self, elf, a):
        self.elf, self.a = elf, a
        self.configurator = None         # the address it opens at, once it is served

    def craft(self, name):
        return Craft(name, AIRCRAFT[name], self.elf, self.a, self.a.cli if name == self.a.aircraft else ())

    def first(self):
        """The aircraft of the command line."""
        craft = self.craft(self.a.aircraft)
        if self.a.fresh or self.a.cli:
            craft.fw.forget()            # now only: coming back to it keeps what was changed since
        return craft

    def page_config(self, craft):
        extra = craft.setup["extra"]
        return {
            **model_config(craft.name, craft.fdm), "name": craft.title, "watch": False, "idle": craft.idle,
            # an RC pilot stands beside the runway
            "pilot": {"along": self.a.pilot_along_m, "side": self.a.pilot_side_m},
            "modes": [label for label, _ in MODES],
            "extra": {"name": extra["name"], "start": extra.get("start", 0),
                      "positions": [label for label, _ in extra["positions"]]},
            "choices": [{"id": n, **{k: s[k] for k in ("name", "size", "kind", "about")}} for n, s in AIRCRAFT.items()],
            "configurator": {"url": self.configurator,
                             "address": "tcp://127.0.0.1:%d" % uart_port(fw_.CONFIGURATOR_UART)},
        }


def fly(sim, gui, hangar, seconds=None):
    """The real-time loop, until Ctrl-C (or for `seconds` of wall time)."""
    start = time.perf_counter()
    due = start                          # when the next cycle is due on the wall clock
    paused_by_user = False
    speed, mark_wall, mark_n = 1.0, start, 0
    sim.fw.boot()

    def fits(fw, want):
        return fw.no_receiver or radio_link.rate_fits(fw.radio_configured, want)

    while seconds is None or time.perf_counter() - start < seconds:
        for name, value in gui.take_commands():
            if name == "reset":
                sim.reset("user")
            elif name == "wind":
                sim.set_wind(value)
            elif name == "pause":
                paused_by_user = not paused_by_user
            elif name == "aircraft" and value != sim.craft.name:
                sim.fw.shutdown()
                sim.change(hangar.craft(value))
                gui.config = hangar.page_config(sim.craft)
                print("%s. Configuration: %s" % (sim.craft.title, sim.fw.rundir), flush=True)
                paused_by_user = False
                want = sim.link.rate()
                if want and not fits(sim.fw, want):
                    sim.fw.radio_rate = want
                sim.fw.boot()
            elif name == "defaults" and value == sim.craft.name:      # not one that another page changed to
                sim.fw.shutdown()
                sim.fw = sim.craft.fw = sim.fw.again(sim.link.rate())
                sim.fw.forget()
                sim.rebooted()
                sim.reset("defaults")
                paused_by_user = False
                sim.fw.boot()
        fw = sim.fw
        want = sim.link.rate() if fw.ready else None
        if want and sim.status and not fits(fw, want):
            # a radio's telemetry is a setting of the firmware: it restarts once
            sim.link.setup = "wait" if sim.parked and not sim.status[0] else "land"
            if sim.link.setup == "wait":
                sim.fw.shutdown()
                fw = sim.fw = sim.craft.fw = sim.fw.again(want)
                sim.rebooted()
                print("telemetry for the radio, %d bytes/s: the firmware restarts" % want, flush=True)
                fw.boot()
        elif want:
            sim.link.setup = "firmware" if fw.no_receiver else "ok"
        if fw.error:
            gui.publish(sim.state("error", speed, True))
            raise RuntimeError(fw.error)
        if fw.ready and fw.exited:
            print("the firmware rebooted, starting it again", flush=True)
            sim.rebooted()
            fw.boot()
        pilot = gui.pilot_input()
        absent = pilot is None or pilot[0] > INPUT_TIMEOUT
        parked = sim.parked
        if not absent:
            sim.set_input(*pilot[1:])
        elif parked:
            sim.nobody()
        # Nobody at the sticks with the aircraft moving: it stops where it is. Parked on the
        # ground its clock keeps running, but for the pilot's own pause.
        paused = paused_by_user or (absent and not parked and not sim.crash)
        if not fw.ready:
            gui.publish(sim.state("boot", speed, paused))
            time.sleep(0.02)
            due = mark_wall = time.perf_counter()
            mark_n = sim.n
            continue
        sim.step(paused)
        gui.publish(sim.state("ok", speed, paused))
        now = time.perf_counter()
        if now - mark_wall >= 1.0:
            speed = (sim.n - mark_n) * DT / (now - mark_wall)
            mark_wall, mark_n = now, sim.n
        due += DT
        if due > now:
            time.sleep(due - now)
        elif now - due > MAX_LAG:
            due = now                    # too slow: run late rather than rush to catch up


def claim(folder):
    """The folder with the configurations for this simulator alone: a second one would write to the
    same settings, or delete them (--fresh). -> an open file, to keep until the end; None: taken."""
    os.makedirs(folder, exist_ok=True)
    f = open(os.path.join(folder, "in-use"), "a")
    try:
        if os.name == "nt":
            import msvcrt
            f.seek(0)
            msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.close()
        return None
    return f


def default_elf():
    """As sitl/common.ps1 finds it."""
    checkout = os.environ.get("WINGFLIGHT_FIRMWARE_DIR") or os.path.join(ROOT, "work", "wingflight-firmware")
    return os.path.join(checkout, "obj", "main", "wingflight_SITL.elf")


def main():
    ap = argparse.ArgumentParser(description="Fly a model aircraft by hand on the Wingflight SITL.")
    ap.add_argument("elf", nargs="?", default=default_elf(), help="wingflight_SITL.elf (default: %(default)s)")
    ap.add_argument("--aircraft", default="wingflight_edf_jet", metavar="NAME", type=lambda n: ALIASES.get(n, n),
                    choices=[*AIRCRAFT],
                    help="at the start; the page changes it. One of %s, or for short %s"
                         % (", ".join(AIRCRAFT), ", ".join(ALIASES)))
    ap.add_argument("--wind", choices=list(jb.WIND_LEVELS), default="off", help="at the start; the page changes it in flight")
    ap.add_argument("--cli", action="append", default=[], metavar="COMMAND",
                    help="extra CLI command for the first configuration (repeatable; starts it over)")
    ap.add_argument("--dir", metavar="DIR", default=WORK,
                    help="where every aircraft keeps its configuration, in DIR/<aircraft> (default work/fly/)")
    ap.add_argument("--fresh", action="store_true", help="throw the stored configuration away and start over")
    ap.add_argument("--configurator", metavar="URL", default=CONFIGURATOR,
                    help="web build of the Configurator that the page opens (%(default)s)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="of the page (%(default)s)")
    ap.add_argument("--pilot-along-m", type=float, default=0.0, help="where the pilot stands, along the runway from the start")
    ap.add_argument("--pilot-side-m", type=float, default=15.0, help="and to the right of it (negative: left)")
    ap.add_argument("--no-browser", action="store_true", help="do not open the page")
    ap.add_argument("--seconds", type=float, help=argparse.SUPPRESS)          # for the tests
    a = ap.parse_args()

    elf = os.path.abspath(a.elf)
    if not os.path.isfile(elf):
        ap.error("no such file: %s (setup-sitl.ps1 builds it)" % elf)
    lock = claim(a.dir)
    if not lock:
        ap.error("another simulator uses %s: end that one first" % os.path.abspath(a.dir))
    if fw_.ports_taken():
        ap.error("another SITL is running on TCP port %d: end that one first" % uart_port(fw_.MSP_UART))
    hangar = Hangar(elf, a)
    craft = hangar.first()
    radio = radio_link.RadioLink()
    try:
        sim = Simulator(craft, radio)
    except OSError:
        ap.error("UDP port %d is taken: another simulator or bridge is running" % craft.cfg.recv_port)
    gui = GuiServer(hangar.page_config(craft),
                    {"reset": None, "pause": None, "wind": tuple(jb.WIND_LEVELS), "aircraft": tuple(AIRCRAFT),
                     "defaults": tuple(AIRCRAFT)}, port=a.port, radio=radio)
    gui.start()
    print("%s. Flying field: %s" % (craft.title, gui.url))
    print("Configurator: tcp://127.0.0.1:%d. Configuration: %s. Ctrl-C ends."
          % (uart_port(fw_.CONFIGURATOR_UART), craft.fw.rundir), flush=True)
    configurator = WebConfigurator(os.path.join(a.dir, "configurator"), uart_port(fw_.CONFIGURATOR_UART),
                                   lambda: sim.fw.ready and not sim.fw.exited, gui.port + 1, a.configurator)
    configurator.start()
    hangar.configurator = configurator.url
    gui.config = hangar.page_config(craft)
    if not a.no_browser:
        webbrowser.open(gui.url)
    raise_priority()
    code = 0
    try:
        fly(sim, gui, hangar, a.seconds)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print("ERROR:", e)
        code = 1
    finally:
        sim.fw.shutdown()
        sim.craft.close()
        gui.stop()
        lock.close()
    print("%.0f s flown" % (sim.flown * DT))
    return code


if __name__ == "__main__":
    sys.exit(main())
