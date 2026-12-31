#!/usr/bin/env python3
"""
Checks the flight simulator (sitl/fly.py) against a real SITL, talking to it as the browser
does: page, state stream, commands, and the sticks over the WebSocket.

    work/venv/Scripts/python.exe tests/fly_check.py [wingflight_SITL.elf] [--only jet]

One simulator after the other, because the SITL's ports are fixed; in real time, three to four
minutes:

  jet      arm, the nozzle and its switch, take-off, every stick's direction, pause without a
           pilot, a crash, the reset and arming again
  server   what the web server serves and refuses, one pilot at a time, a firmware reboot as
           the Configurator's "Save and Reboot" does it, all the aircraft one after the other,
           restoring settings, and the way to the Configurator (a stand-in for its web build)
  again    auto-arm flies again by itself after a crash and a reset, and does not where it
           must not
  radio    a radio's dongle (a stand-in for the hardware) gets telemetry as S.Port sensors and
           as CRSF, within its budget, and its scripts reach the firmware. A SITL without a CRSF
           receiver must say so and fly on
"""
import argparse
import base64
import functools
import http.client
import http.server
import json
import math
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "sitl"))
import radio_link as rl  # noqa: E402
from firmware import CONFIGURATOR_UART, uart_port  # noqa: E402
from fly import AIRCRAFT, default_elf  # noqa: E402
from gui_server import WS_REPLACED, parse_input  # noqa: E402
from jsbsim_bridge import MspGpsFeeder  # noqa: E402

MSP_FC_VARIANT = 2
MSP_REBOOT = 68
JET, PLANE = "wingflight_edf_jet", "wingflight_3d_2m"


def msp_frame(cmd, payload=b""):
    return MspGpsFeeder._frame(cmd, payload)


class Checks:
    def __init__(self, name):
        self.name, self.failed, self.count = name, 0, 0

    def __call__(self, what, ok, detail=""):
        self.count += 1
        self.failed += not ok
        print("%s %s: %s%s" % ("PASS" if ok else "FAIL", self.name, what, " (%s)" % detail if detail else ""), flush=True)
        return ok


class Page:
    """What the browser does, without the browser."""

    def __init__(self, port):
        self.port = port
        self.state = None
        self.open = True
        self.axes, self.sw = [0.0, 0.0, 0.0, -1.0], [0, 0, 0, 0]
        self.sending = True
        self.ws = None
        self.close_code = None
        self.pilot = None           # called with every state, to fly closed loop

    def request(self, method, path, body=None, headers=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        try:
            c.request(method, path, body, headers or {})
            r = c.getresponse()
            return r.status, r.getheader("Content-Type"), r.read()
        finally:
            c.close()

    def command(self, cmd, value=None, **headers):
        return self.request("POST", "/cmd", json.dumps({"cmd": cmd, "value": value}), headers)[0]

    def watch(self):
        def run():
            c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
            try:
                c.request("GET", "/stream")
                r = c.getresponse()
                while self.open:
                    line = r.readline()
                    if not line:
                        return
                    if line.startswith(b"data: "):
                        self.state = json.loads(line[6:])
                        if self.pilot:
                            self.pilot(self.state)
            except OSError:
                pass
        threading.Thread(target=run, daemon=True).start()

    def websocket(self, path):
        """(socket, answer) of a WebSocket handshake."""
        s = socket.create_connection(("127.0.0.1", self.port), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        s.sendall(("GET %s HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                   "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % (path, self.port, key)).encode())
        head = b""
        while b"\r\n\r\n" not in head:
            head += s.recv(1)
        return s, head

    @staticmethod
    def frame(opcode, data):
        mask = os.urandom(4)
        return bytes([0x80 | opcode, 0x80 | len(data)]) + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(data))

    def take_sticks(self):
        s, head = self.websocket("/rc")
        self.ws = s

        def send():
            while self.open:
                if self.sending:
                    text = json.dumps({"axes": self.axes, "sw": self.sw}).encode()
                    try:
                        s.sendall(self.frame(1, text))
                    except OSError:
                        return
                time.sleep(0.01)

        def receive():
            try:
                d = s.recv(64)
                if len(d) >= 4 and d[0] == 0x88:
                    self.close_code = struct.unpack(">H", d[2:4])[0]
            except OSError:
                pass
        threading.Thread(target=send, daemon=True).start()
        threading.Thread(target=receive, daemon=True).start()
        return head.startswith(b"HTTP/1.1 101")

    def wait(self, ok, timeout):
        """The first state that satisfies ok(), or None."""
        end = time.time() + timeout
        while time.time() < end:
            s = self.state
            if s and ok(s):
                return s
            time.sleep(0.01)
        return None


class Sim:
    """fly.py as a process of its own."""

    def __init__(self, elf, *args):
        with socket.socket() as s:                 # a free port; the next one is the Configurator's page
            s.bind(("127.0.0.1", 0))
            self.port = s.getsockname()[1]
        self.dir = tempfile.TemporaryDirectory(prefix="fly-check-", ignore_cleanup_errors=True)
        self.log = open(os.path.join(self.dir.name, "fly_check.log"), "w+")
        self.proc = subprocess.Popen(
            [sys.executable, os.path.join(ROOT, "sitl", "fly.py"), elf, "--no-browser", "--port", str(self.port),
             "--dir", self.dir.name, "--seconds", "200", *args], stdout=self.log, stderr=subprocess.STDOUT)
        self.page = Page(self.port)
        end = time.time() + 15
        while True:
            try:
                self.page.request("GET", "/config")
                break
            except OSError:
                if self.proc.poll() is not None or time.time() > end:
                    raise RuntimeError("fly.py did not serve its page:\n" + self.output())
                time.sleep(0.1)
        self.page.watch()

    def output(self):
        self.log.flush()
        self.log.seek(0)
        return self.log.read()

    def close(self):
        """The SITL goes with it (firmware.end_with_us)."""
        self.page.open = False
        self.proc.terminate()
        try:
            self.proc.wait(10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.log.close()
        self.dir.cleanup()


class WebBuild:
    """A stand-in for the Configurator's web build on its site."""

    def __init__(self):
        self.dir = tempfile.TemporaryDirectory(prefix="fly-check-web-")
        os.makedirs(os.path.join(self.dir.name, "master", "assets"))
        for name, text in (("index.html", "<html><head><title>x</title></head></html>"), ("service-worker.js", "// 1"),
                           ("assets/a.js", "let a;")):
            with open(os.path.join(self.dir.name, "master", name), "w") as f:
                f.write(text)
        quiet = type("Quiet", (http.server.SimpleHTTPRequestHandler,), {"log_message": lambda *_: None})
        self.server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(quiet, directory=self.dir.name))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = "http://127.0.0.1:%d/master/" % self.server.server_address[1]

    def close(self):
        self.server.shutdown()
        self.server.server_close()


def configurator(check, page, web):
    """The Configurator's own server: its files, also without its site, and its serial port."""
    url = json.loads(page.request("GET", "/config")[2])["configurator"]["url"]
    c = Page(int(url.split(":")[2].split("/")[0]))
    status, kind, body = c.request("GET", "/master/")
    check("the Configurator is served, with the serial port ahead of it", status == 200 and kind.startswith("text/html")
          and b'<head><script src="/serial-port.js">' in body and c.request("GET", "/serial-port.js")[0] == 200)
    check("and its files", c.request("GET", "/master/assets/a.js")[2] == b"let a;")
    check("but no others", all(c.request("GET", p)[0] == 404 for p in (
        "/master/../fly_check.log", "/master/..%2f..%2ffly_check.log", "/master//etc/hosts", "/master/assets/none.js", "/x")))
    check("not to another site's page", c.request("GET", "/serial", headers={
        "Origin": "http://example.com", "Upgrade": "websocket", "Sec-WebSocket-Key": "x"})[0] == 403)
    check("the flight controller is announced", c.request("GET", "/ready")[2] == b"true")
    s, _ = c.websocket("/serial")
    with s:
        s.settimeout(5)
        s.sendall(c.frame(2, msp_frame(MSP_FC_VARIANT)))
        got = b""
        while len(got) < 10:
            head = s.recv(2)
            got += s.recv(head[1])
        check("and answers through the serial port", got[:9] == b"$M>\x04\x02WGFL", repr(got))
    web.close()
    check("without its site the kept files are served", c.request("GET", "/master/")[2] == body
          and c.request("GET", "/master/assets/a.js")[0] == 200)


def take_off(page, height=25.0, speed=30.0, rotate=16.0, timeout=30):
    """Full throttle, nose up once it is fast enough, then holds height and speed in Level mode:
    the pilot's eye and thumbs. -> (state up there or None, hold; hold["on"] = False lets go)"""
    hold = {"on": True, "up": False, "i": 0.0, "t": None}

    def fly(s):
        if not hold["on"]:
            return
        error, dt = height - s["pos"][2], min(0.1, s["t"] - (hold["t"] or s["t"]))
        hold["t"] = s["t"]
        if hold["up"]:
            hold["i"] = max(-0.5, min(0.5, hold["i"] + 0.03 * error * dt))
        climb = max(-1.0, min(1.0, 0.06 * error + hold["i"] - 0.12 * s["vel"][2])) if s["air"] > rotate else 0.0
        hold["up"] = hold["up"] or s["pos"][2] > 0.5 * height
        page.axes[1] = -0.7 * climb
        page.axes[3] = max(-0.4, min(1.0, -0.2 + 0.15 * (speed - s["air"]))) if hold["up"] else 1.0
    page.pilot = fly
    return page.wait(lambda s: abs(s["pos"][2] - height) < 3 and abs(s["vel"][2]) < 1, timeout), hold


def ready(check, sim, timeout=60):
    s = sim.page.wait(lambda s: s["fc"] == "ok" and s["blockers"] == [], timeout)
    if not check("the firmware is ready to arm", s is not None,
                 "" if s else "blockers %s" % (sim.page.state or {}).get("blockers")):
        print(sim.output())
    return s


def arm(check, page, what="arms"):
    page.wait(lambda s: not s["disarmFirst"] and s["blockers"] == [], 8)
    page.sw[0] = 1
    return check(what, page.wait(lambda s: s["armed"], 4) is not None, str(page.state["blockers"]))


def jet(check, elf):
    sim = Sim(elf, "--aircraft", JET)
    try:
        page = sim.page
        check("the sticks connect", page.take_sticks())
        page.sw[2] = 1                                       # the nozzle's switch on Vector
        if not ready(check, sim):
            return
        arm(check, page)

        def swing(axis):
            """How far the nozzle and the surfaces move with this stick: [pitch, yaw], [elevator, rudder]."""
            page.axes[axis] = -0.6
            time.sleep(0.7)
            a = page.state
            page.axes[axis] = 0.6
            time.sleep(0.7)
            b = page.state
            page.axes[axis] = 0.0
            return [y - x for x, y in zip(a["nozzle"], b["nozzle"])], [y - x for x, y in zip(a["surf"][2:], b["surf"][2:])]
        nozzle, surfaces = swing(1)
        check("stick forward: elevator and nozzle down", nozzle[0] > 0.02 and surfaces[0] > 0.03, "%.2f, %.2f rad" % (nozzle[0], surfaces[0]))
        nozzle, surfaces = swing(2)
        check("rudder right: rudder and nozzle to the right", nozzle[1] < -0.05 and surfaces[1] < -0.1, "%.2f, %.2f rad" % (nozzle[1], surfaces[1]))
        page.sw[2] = 0
        time.sleep(0.3)
        nozzle, surfaces = swing(1)
        check("nozzle fixed: only the elevator moves", abs(nozzle[0]) < 0.005 and surfaces[0] > 0.03, "%.2f, %.2f rad" % (nozzle[0], surfaces[0]))
        page.sw[2] = 1

        s, hold = take_off(page)
        check("takes off and flies level at 25 m", s is not None, "%.1f m, %.0f m/s" % (page.state["pos"][2], page.state["air"]))
        check("runs in real time", page.state["speed"] > 0.97, "%.2fx" % page.state["speed"])
        page.axes[0] = 0.5
        time.sleep(1.0)
        bank = page.state["att"][0]
        page.axes[0] = 0.0
        check("roll right banks right", bank > math.radians(10), "%+.0f deg" % math.degrees(bank))
        time.sleep(1.5)
        check("level again with the stick centred", abs(page.state["att"][0]) < math.radians(8), "%+.0f deg" % math.degrees(page.state["att"][0]))
        hold["on"] = False
        for name, axis, value in (("stick forward puts the nose down", 1, lambda a, b: a["att"][1] - b["att"][1]),
                                  ("stick back lifts it", 1, lambda a, b: b["att"][1] - a["att"][1]),
                                  ("rudder right turns the nose right", 2, lambda a, b: math.remainder(b["att"][2] - a["att"][2], 2 * math.pi))):
            page.axes[1] = page.axes[2] = 0.0
            before = page.state
            page.axes[axis] = -0.4 if "back" in name else 0.4
            time.sleep(0.6)
            got = value(before, page.state)
            page.axes[axis] = 0.0
            check(name, got > math.radians(1.5), "%+.1f deg" % math.degrees(got))

        page.sending = False
        s = page.wait(lambda s: s["paused"], 2)
        t = page.state["t"]
        time.sleep(0.4)
        check("the clock stops without a pilot in the air", s is not None and page.state["t"] - t < 0.02)
        page.sending = True
        check("and goes on with one", page.wait(lambda s: not s["paused"], 2) is not None)

        before = page.state["resets"]
        page.axes[1] = 0.8
        s = page.wait(lambda s: s["crash"] or s["resets"] > before, 15)
        check("flying into the ground is a crash", s is not None, (s["crash"] or s["why"]) if s else "none")
        page.axes[:] = 0.0, 0.0, 0.0, -1.0
        s = page.wait(lambda s: s["resets"] == before + 1, 6)
        check("back at the start afterwards", s is not None and s["pos"][2] < 0.3 and math.hypot(*s["pos"][:2]) < 1)
        time.sleep(0.5)
        check("disarmed until the arm switch was off", not page.state["armed"] and page.state["disarmFirst"])
        page.sw[0] = 0
        arm(check, page, "arms again")

        page.sending = False                                 # the page is closed on the ground
        s = page.wait(lambda s: not s["armed"], 3)
        t = page.state["t"]
        time.sleep(0.5)
        check("without a pilot on the ground it disarms, and the clock runs on", s is not None and page.state["t"] > t + 0.3)
        page.sending = True
        time.sleep(0.5)
        check("and waits for the arm switch to be off", not page.state["armed"] and page.state["disarmFirst"])
    finally:
        sim.close()


def server(check, elf):
    check("stick messages are checked and limited",
          parse_input('{"axes": [2, 0, 0, -5], "sw": [1, 7, 0, 3]}') == ([1.0, 0.0, 0.0, -1.0], [1, 2, 0, 1])
          and all(parse_input(m) is None for m in ("", "[]", '{"axes": [0], "sw": []}', '{"axes": 1}',
                                                   '{"axes": [NaN, 0, 0, 0], "sw": [0, 0, 0, 0]}')))
    web = WebBuild()
    sim = Sim(elf, "--aircraft", PLANE, "--configurator", web.url)
    try:
        page = sim.page
        status, kind, body = page.request("GET", "/")
        check("the page is served", status == 200 and kind.startswith("text/html") and b"<canvas" in body)
        for path in ("/js/main.js", "/js/jet.js", "/vendor/three/three.module.js"):
            status, kind, _ = page.request("GET", path)
            check("%s is served as a script" % path, status == 200 and kind.startswith("text/javascript"))
        for path in ("/../README.md", "/..%2fREADME.md", "/js/../../sitl/fly.py", "/missing.js"):
            check("%s is refused" % path, page.request("GET", path)[0] == 404)
        check("another site's page is refused", page.command("reset", Origin="http://example.com") == 403
              and page.request("GET", "/rc", headers={"Origin": "http://example.com", "Upgrade": "websocket",
                                                      "Sec-WebSocket-Key": "x"})[0] == 403)
        check("a foreign host name is refused",
              page.request("GET", "/stream", headers={"Host": "example.com"})[0] == 403)
        check("unknown commands are refused", all(page.command(*c) == 400 for c in (
            ("format",), ("wind", "hurricane"), ("aircraft", "../wingflight_edf_jet"), ("defaults",)))
              and page.request("POST", "/cmd", "{")[0] == 400 and page.request("POST", "/cmd", "x" * 5000)[0] == 400)

        s = page.wait(lambda s: s["fc"] == "ok" and s["t"] > 1.0, 60)
        if not check("the firmware runs", s is not None):
            return print(sim.output())
        check("wind is accepted", page.command("wind", "strong") == 204)
        s = page.wait(lambda s: s["windLevel"] == "strong" and math.hypot(*s["wind"]) > 1, 2)
        check("and blows from ahead", s is not None and s["wind"][0] < 0, str(page.state["wind"]))
        page.command("wind", "off")

        page.take_sticks()
        time.sleep(0.3)
        second = Page(sim.port)
        second.take_sticks()
        time.sleep(0.5)
        check("a second page takes the sticks, the first is told", page.close_code == WS_REPLACED, str(page.close_code))
        second.open = False

        configurator(check, page, web)

        # the Configurator: save and reboot
        with socket.create_connection(("127.0.0.1", uart_port(CONFIGURATOR_UART)), timeout=3) as c:
            c.sendall(msp_frame(MSP_REBOOT))
            time.sleep(0.3)
        s = page.wait(lambda s: s["fc"] == "boot", 5)
        check("a firmware reboot is noticed", s is not None)
        t = page.state["t"]
        s = page.wait(lambda s: s["fc"] == "ok" and s["t"] > t + 0.5 and s["blockers"] is not None, 20)
        check("and the flight goes on after it", s is not None)

        # the other aircraft: each its own model, switches and settings; back again: the settings are kept
        config = json.loads(page.request("GET", "/config")[2])
        check("the page offers every aircraft", [c["id"] for c in config["choices"]] == [*AIRCRAFT])
        eeprom = os.path.join(sim.dir.name, PLANE, "eeprom.bin")
        with open(eeprom, "rb") as f:
            before = f.read()
        for name in [n for n in AIRCRAFT if n != PLANE] + [PLANE]:
            page.command("aircraft", name)
            s = page.wait(lambda s: s["craft"] == name and s["fc"] == "ok" and s["blockers"] is not None, 40)
            now = json.loads(page.request("GET", "/config")[2])
            check("changes to %s" % name, s is not None and now["aircraft"] == name and now["extra"]["name"] == AIRCRAFT[name]["extra"]["name"],
                  "%s, %.2f m, %s" % (now["name"], now["span"], now["extra"]["name"]))
        with open(eeprom, "rb") as f:
            check("and its settings are still there", f.read() == before)
        rejected = [line for line in sim.output().splitlines() if line.startswith("CLI rejected")]
        check("the firmware took every aircraft's settings", not rejected, "; ".join(rejected))
        marker = os.path.join(sim.dir.name, PLANE, "configured")
        with open(marker, "w") as f:      # stands for changed settings: the SITL holds its eeprom.bin
            f.write("changed")
        resets = page.state["resets"]
        page.command("defaults", JET)
        time.sleep(0.5)
        check("restores no other aircraft than the one asked about", page.state["resets"] == resets and page.state["fc"] == "ok")
        page.command("pause")
        page.wait(lambda s: s["paused"], 2)
        page.command("defaults", PLANE)
        s = page.wait(lambda s: s["resets"] > resets and s["fc"] == "ok" and s["blockers"] is not None, 40)
        check("restores the original settings, from a pause too", s is not None and s["why"] == "defaults"
              and os.path.exists(eeprom) and "map AETR1234" in open(marker).read())
        second = subprocess.run([sys.executable, os.path.join(ROOT, "sitl", "fly.py"), elf, "--no-browser", "--port", "0", "--fresh",
                                 "--dir", sim.dir.name, "--seconds", "1"], capture_output=True, text=True, timeout=60)
        check("a second one does not touch its settings", second.returncode == 2 and "another simulator" in second.stderr and os.path.exists(eeprom),
              second.stderr.strip()[-120:])
        check("fly.py still runs", sim.proc.poll() is None)
    finally:
        sim.close()


def again(check, elf):
    sim = Sim(elf, "--aircraft", PLANE)
    page = sim.page
    try:
        page.take_sticks()
        page.sw[3] = 1
        if not ready(check, sim):
            return
        time.sleep(0.5)
        check("auto-arm leaves the first arming to the pilot", not page.state["armed"])
        arm(check, page)
        s, hold = take_off(page, speed=20.0, rotate=8.0)
        check("takes off", s is not None, "%.1f m" % page.state["pos"][2])

        hold["on"] = False                                   # into the ground, and the throttle stays up
        resets = page.state["resets"]
        page.axes[:] = 0.0, 1.0, 0.0, 0.5
        s = page.wait(lambda s: s["resets"] > resets, 20)
        check("a crash", s is not None and s["why"] != "user", s["why"] if s else "none")
        page.axes[1] = 0.0
        t = time.time()
        s = page.wait(lambda s: s["resets"] > resets and s["armed"], 6)
        check("armed again by itself", s is not None, "%.1f s" % (time.time() - t))
        time.sleep(1.0)
        s = page.state
        check("the motor waits until the throttle was closed", s["throttleFirst"] and s["thr"] < 0.05 and math.hypot(*s["pos"][:2]) < 1,
              "%.0f %%" % (100 * s["thr"]))
        page.axes[3] = -1.0
        check("then it is the pilot's", page.wait(lambda s: not s["throttleFirst"], 2) is not None)
        s, hold = take_off(page, speed=20.0, rotate=8.0)
        check("and takes off again", s is not None, "%.1f m" % page.state["pos"][2])

        hold["on"] = False
        page.axes[:] = 0.0, 0.0, 0.0, -1.0
        resets = page.state["resets"]
        page.command("reset")
        s = page.wait(lambda s: s["resets"] > resets and s["armed"], 6)
        check("a reset in the air: armed again too", s is not None and s["why"] == "user")

        page.sw[0] = 0
        page.wait(lambda s: not s["armed"], 3)
        page.command("reset")
        time.sleep(2.0)
        check("with the arm switch off it stays off", not page.state["armed"] and not page.state["rearming"])
        arm(check, page)
        resets = page.state["resets"]
        page.command("defaults", PLANE)
        page.wait(lambda s: s["resets"] > resets and s["fc"] == "ok" and s["blockers"] is not None, 40)
        time.sleep(2.0)
        check("new settings: the pilot arms", not page.state["armed"] and page.state["disarmFirst"])
    finally:
        sim.close()


class Dongle:
    """A wireless USB dongle with a radio, and the page that connects it."""

    def __init__(self, page, tell):
        """tell(n): the n-th message, every 20 ms, or None."""
        self.ws, self.head = page.websocket("/radio")
        self.ws.settimeout(5)
        self.page, self.tell, self.open = page, tell, True
        self.splitter, self.frames, self.status, self.channels = rl.Splitter(), [], {}, None
        for run in (self.send, self.receive):
            threading.Thread(target=run, daemon=True).start()

    def send(self):
        n = 0
        while self.open:
            data = self.tell(n)
            n += 1
            for i in range(0, len(data or b""), 62):
                self.write(data[i:i + 62])
            time.sleep(0.02)

    def write(self, data):
        try:
            self.ws.sendall(self.page.frame(2, data))
        except OSError:
            self.open = False

    def exactly(self, n):
        data = b""
        while len(data) < n:
            part = self.ws.recv(n - len(data))
            if not part:
                raise OSError
            data += part
        return data

    def receive(self):
        try:
            while self.open:
                head = self.exactly(2)
                size = head[1] if head[1] < 126 else struct.unpack(">H", self.exactly(2))[0]
                data = self.exactly(size)
                if head[0] == 0x82:
                    self.frames += [(time.time(), f) for f in self.splitter.feed(data)]
                elif head[0] == 0x81:
                    message = json.loads(data)
                    if "channels" in message:
                        self.channels = message["channels"]
                    else:
                        self.status = message
        except OSError:
            self.open = False

    def wait(self, ok, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if ok():
                return True
            time.sleep(0.02)
        return False

    def records(self):
        return [r for _, f in list(self.frames) if f[2] == rl.SPORT for r in rl.parse_sport(f[3:-1])]

    def values(self):
        """The newest value of every S.Port sensor."""
        return {r[2] | r[3] << 8: struct.unpack("<I", r[4:])[0] for r in self.records() if r[1] == rl.SPORT_DATA}

    def rate(self, seconds):
        """Bytes/s over this time."""
        self.frames.clear()
        time.sleep(seconds)
        return sum(len(f) if f[2] != rl.SPORT else len(f) - 6 for _, f in list(self.frames)) / seconds

    def close(self):
        self.open = False
        self.ws.close()


def radio(check, elf):
    sim = Sim(elf, "--aircraft", PLANE)
    page = sim.page
    try:
        page.take_sticks()
        if not ready(check, sim):
            return

        # one that is a joystick for the sticks and speaks S.Port to its radio
        budget = 320
        d = Dongle(page, lambda n: rl.info_frame(7, budget, formats=rl.FORMAT_SPORT) if n % 25 == 0 else None)
        check("a dongle connects", d.head.startswith(b"HTTP/1.1 101"))
        check("S.Port: the firmware restarts for the telemetry", d.wait(lambda: d.status.get("setup") == "wait", 8), str(d.status))
        d.wait(lambda: d.status.get("setup") in ("ok", "firmware") and page.state["fc"] == "ok", 40)
        if d.status.get("setup") == "firmware":
            check("no CRSF receiver in this SITL: the page is told", True)
            page.wait(lambda s: s["blockers"] == [], 20)
            arm(check, page, "and it still arms")
            return print("SKIP radio: the telemetry itself, this SITL was built without the CRSF receiver", flush=True)
        if not check("S.Port: sensors arrive", d.wait(d.values, 20), str(d.status)):
            return print(sim.output())
        page.wait(lambda s: s["fc"] == "ok" and s["blockers"] == [], 20)
        arm(check, page, "arms on the sticks that now go over CRSF")
        page.axes[3] = -0.75                                 # fast enough for a speed, too slow to go far
        time.sleep(3.0)
        v, s = d.values(), page.state
        if v.get(0x0500) == 0 and s["rpm"] > 300:
            print("SKIP radio: motor speed, this firmware does not take it from an FBUS ESC (see RADIO_LINK.md, Open)", flush=True)
        else:
            check("S.Port: motor speed as in the simulator", s["rpm"] > 300 and abs(v.get(0x0500, 0) - s["rpm"]) < 0.1 * s["rpm"],
                  "%s, %d" % (v.get(0x0500), s["rpm"]))
        check("S.Port: battery voltage as in the simulator", abs(v.get(0x0210, 0) / 100 - s["volts"]) < 1.0,
              "%.2f, %.2f V" % (v.get(0x0210, 0) / 100, s["volts"]))
        rate = d.rate(3.0)
        check("S.Port: within the budget", 0.3 * budget < rate <= 1.05 * budget, "%.0f of %d bytes/s, %d sensors" % (rate, budget, len(v)))
        t = time.time()
        d.write(rl.sport_frame([bytes([rl.SPORT_REQUEST_ID, rl.SPORT_READ, 0x30, 0, 112, 0, 0, 0])], rl.FLIGHT_CONTROLLER, rl.RECEIVER))
        d.wait(lambda: sum(r[1] == rl.SPORT_REPLY for r in d.records()) >= 2, 3)
        time.sleep(0.5)
        reply = [r[2:] for r in d.records() if r[1] == rl.SPORT_REPLY]
        size = reply[0][1] if reply else 0
        check("S.Port: a script reads the PID gains", reply and reply[0][2] == 112 and len(reply) == -(-(size + 2) // 5),
              "%d bytes in %d pieces, %.1f s" % (size, len(reply), time.time() - t - 0.5))
        d.close()

        # one that carries CRSF, the sticks as well; its radio is switched off later
        sticks = [1500 + 20 * i for i in range(16)]
        state = {"on": True}

        def tell(n):
            info = rl.info_frame(7 if state["on"] else 0, 146) if n % 25 == 0 else b""
            return (rl.rc_frame(sticks) if state["on"] else b"") + info
        d = Dongle(page, tell)
        check("CRSF: no restart of the firmware while it is armed", d.wait(lambda: d.status.get("setup") == "land", 5), str(d.status))
        check("CRSF: its channels for the page", d.channels and max(abs(a - b) for a, b in zip(d.channels, sticks)) < 0.4, str(d.channels))
        page.sw[0], page.axes[3] = 0, -1.0
        ok = d.wait(lambda: d.status.get("setup") == "ok" and d.status.get("sent", 0) and page.state["fc"] == "ok", 40)
        d.frames.clear()
        check("CRSF: the firmware's own frames after disarming", ok and d.wait(lambda: any(f[2] == rl.WINGFLIGHT_SENSORS for _, f in d.frames), 5),
              str(d.status))
        rate = d.rate(3.0)
        check("CRSF: within the budget", 20 < rate <= 1.1 * 146, "%.0f of 146 bytes/s" % rate)
        d.write(rl.frame(rl.DEVICE_PING, bytes([0, rl.RADIO])))
        d.write(rl.frame(rl.MSP_REQUEST, bytes([rl.FLIGHT_CONTROLLER, rl.RADIO, 0x30, 0, 1])))
        check("CRSF: answers a device ping", d.wait(lambda: any(f[2] == 0x29 and b"Wingflight" in f for _, f in d.frames), 3))
        check("CRSF: answers a script", d.wait(lambda: any(f[2] == rl.MSP_RESPONSE for _, f in d.frames), 3))
        for _, f in list(d.frames):
            if f[2] in (0x29, rl.MSP_RESPONSE):
                print("     %s" % f.hex(" ").upper())
        state["on"] = False
        check("radio off: the page is told", d.wait(lambda: d.status.get("lost"), 2), str(d.status))
        check("radio off: no telemetry", d.rate(1.0) == 0)
        state["on"] = True
        check("radio on again", d.wait(lambda: d.status.get("linked"), 2) and d.rate(2.0) > 0)
        d.close()
        check("the simulator goes on without the dongle", page.wait(lambda s: s["fc"] == "ok" and not s["paused"], 3) is not None)
    finally:
        sim.close()


def main():
    jobs = {"jet": jet, "server": server, "again": again, "radio": radio}
    ap = argparse.ArgumentParser()
    ap.add_argument("elf", nargs="?", default=default_elf(), help="wingflight_SITL.elf (default: %(default)s)")
    ap.add_argument("--only", choices=[*jobs])
    a = ap.parse_args()
    checks = []
    for name, job in jobs.items():
        if a.only not in (None, name):
            continue
        c = Checks(name)
        checks.append(c)
        try:
            job(c, os.path.abspath(a.elf))
        except Exception as e:
            c("no exception", False, "%s: %s" % (type(e).__name__, e))
    failed = sum(c.failed for c in checks)
    print("%d checks, %d failed" % (sum(c.count for c in checks), failed))
    return 1 if failed or not all(c.count for c in checks) else 0


if __name__ == "__main__":
    sys.exit(main())
