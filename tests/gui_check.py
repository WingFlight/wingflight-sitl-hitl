#!/usr/bin/env python
"""Checks the browser as a viewer of the bridge (jsbsim_bridge.py --gui).

    work/venv/Scripts/python.exe tests/gui_check.py

Runs the bridge with --gui on spare ports, without SITL, and talks to it as a
browser would: files, stream, commands, and the requests it must refuse. Also
checks sim_gui's coordinate conversion. Takes about ten seconds. With Node.js on
PATH it checks the browser's interpolation and zoom (gui/js) too. The simulator to fly in,
sitl/fly.py, has its own checks: fly_check.py, test_fly.py.
"""
import http.client
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "sitl"))

import sim_gui  # noqa: E402

failures = 0


def check(name, ok, detail=""):
    global failures
    failures += not ok
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  ({detail})" if detail else ""))


def free_port(kind):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Client:
    def __init__(self, port):
        self.port = port

    def request(self, method, path, body=None, headers=None):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        try:
            conn.request(method, path, body, headers or {})
            reply = conn.getresponse()
            return reply.status, reply.getheader("Content-Type"), reply.read()
        finally:
            conn.close()

    def command(self, cmd, value=None, **headers):
        return self.request("POST", "/cmd", json.dumps({"cmd": cmd, "value": value}), headers)[0]

    def states(self, seconds):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        conn.request("GET", "/stream")
        stream = conn.getresponse()
        end = time.monotonic() + seconds
        states = []
        while time.monotonic() < end:
            line = stream.readline()
            if line.startswith(b"data: "):
                states.append(json.loads(line[6:]))
        conn.close()
        return states


def check_frame():
    frame = sim_gui.FieldFrame(37.6136, -122.3572, 90.0)   # runway to the east
    along, right = frame.position(37.6136, -122.3572 + 0.001)
    check("east of the start is along an eastward runway", abs(along - 88.3) < 0.3 and abs(right) < 0.01,
          f"{along:.1f} m along, {right:.1f} m right")
    along, right = frame.position(37.6136 + 0.001, -122.3572)
    check("north of it is to the left", abs(right + 111.0) < 0.3 and abs(along) < 0.01,
          f"{along:.1f} m along, {right:.1f} m right")


def check_server(client):
    status, kind, body = client.request("GET", "/")
    check("the page is served", status == 200 and kind.startswith("text/html") and b"<canvas" in body)
    for path in ("/js/main.js", "/vendor/three/three.module.js"):
        status, kind, _ = client.request("GET", path)
        check(f"{path} is served as a script", status == 200 and kind.startswith("text/javascript"))
    for path in ("/../README.md", "/..%2fREADME.md", "/js/../../sitl/sim_gui.py", "/missing.js"):
        check(f"{path} is refused", client.request("GET", path)[0] == 404)
    check("another site's page is refused", client.command("reset", Origin="http://example.com") == 403)
    check("a foreign host name is refused",
          client.request("GET", "/stream", headers={"Host": "example.com"})[0] == 403)
    check("an unknown wind level is refused", client.command("wind", "hurricane") == 400)
    check("an unknown command is refused", client.command("format") == 400)
    check("a body that isn't JSON is refused", client.request("POST", "/cmd", "{")[0] == 400)
    check("an oversized body is refused", client.request("POST", "/cmd", "x" * 5000)[0] == 400)


def check_flight(client):
    config = json.loads(client.request("GET", "/config")[2])
    check("the aircraft is described", config["aircraft"] == "wingflight_3d_2m" and config["span"] == 2.0)
    check("and that this page only watches", config["watch"] is True
          and client.request("GET", "/rc", headers={"Upgrade": "websocket", "Sec-WebSocket-Key": "x"})[0] == 404)

    states = client.states(2.0)
    rate = (len(states) - 1) / (states[-1]["t"] - states[0]["t"])
    check("the stream carries every bridge cycle", rate > 110, f"{rate:.0f} of 120 states/s")
    rest = states[-1]
    check("the aircraft rests at the start point",
          max(abs(v) for v in rest["pos"][:2]) < 0.1 and 0.2 < rest["pos"][2] < 0.3
          and abs(math.degrees(rest["att"][1]) - 7.9) < 0.5 and abs(rest["g"] - 1) < 0.1,
          f"pos {rest['pos']}, pitch {math.degrees(rest['att'][1]):.1f} deg")
    check("no flight controller is reported without SITL", rest["fc"] == "off")

    check("wind is accepted", client.command("wind", "strong") == 204)
    windy = client.states(0.5)[-1]
    check("the wind blows against the start heading",
          windy["windLevel"] == "strong" and windy["wind"][0] < -1, f"{windy['wind'][0]} m/s along the runway")
    client.command("wind", "off")
    calm = client.states(0.5)[-1]
    check("wind off stops it", calm["wind"] == [0, 0] and calm["windLevel"] == "off")

    check("reset is accepted", client.command("reset") == 204)
    after = client.states(0.5)[-1]
    check("reset is counted, with its reason", after["resets"] == rest["resets"] + 1 and after["why"] == "user")


BROWSER_CHECK = """
import { StateBuffer } from "./gui/js/link.js";
import { autoZoomFov } from "./gui/js/zoom.js";
const state = (t, resets = 0) => ({ t, resets, pos: [20 * t, 0, 10], vel: [20, 0, 0], q: [1, 0, 0, 0], att: [0, 0, 0], surf: [0, 0, 0, 0] });
const out = {};
// 120 Hz states with up to 6 ms of random delay, drawn at 60 Hz.
const buffer = new StateBuffer();
let seed = 1;
const rand = () => (seed = seed * 16807 % 2147483647) / 2147483647;
const events = [];
for (let i = 0; i < 480; i++) events.push({ at: i / 120 + 0.006 * rand(), t: i / 120 });
events.sort((a, b) => a.at - b.at);
let next = 0, last = null, worst = 0;
for (let frame = 0; frame < 230; frame++) {
  const now = frame / 60;
  while (next < events.length && events[next].at <= now) buffer.push(state(events[next].t), events[next++].at);
  const s = buffer.sample(now);
  if (s && frame > 60) { if (last !== null) worst = Math.max(worst, Math.abs((s.pos[0] - last) * 60 - 20)); last = s.pos[0]; }
}
out.worstSpeedError = worst;
buffer.push(state(0.5, 1), 5);
out.afterReset = buffer.sample(5).pos[0];
out.fov = [10, 25, 100, 5000].map((distance) => autoZoomFov(distance));
console.log(JSON.stringify(out));
"""


def check_browser_code():
    node = shutil.which("node")
    if not node:
        print("SKIP  browser code: Node.js is not on PATH")
        return
    run = subprocess.run([node, "--input-type=module", "-"], input=BROWSER_CHECK, cwd=ROOT,
                         capture_output=True, text=True, timeout=30)
    if run.returncode:
        check("browser code runs", False, run.stderr.strip()[-400:])
        return
    out = json.loads(run.stdout)
    check("motion stays even with jittery messages", out["worstSpeedError"] < 0.5,
          f"off by at most {out['worstSpeedError']:.2f} of 20 m/s")
    check("a reset jumps, it isn't flown", out["afterReset"] == 10)
    near, limit, far, very_far = out["fov"]
    check("auto-zoom: 55 deg near, narrower far away, never below 12 deg",
          near == limit == 55 and 20 < far < 22 and very_far == 12, f"{far:.1f} deg at 100 m")


def main():
    check_frame()
    check_browser_code()

    port = free_port(socket.SOCK_STREAM)
    bridge = subprocess.Popen(
        [sys.executable, os.path.join(ROOT, "sitl", "jsbsim_bridge.py"), "--gui", "--gui-port", str(port),
         "--recv-port", str(free_port(socket.SOCK_DGRAM)), "--send-port", str(free_port(socket.SOCK_DGRAM)),
         "--no-fbus-esc"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        client = Client(port)
        deadline = time.monotonic() + 20
        while True:
            try:
                client.request("GET", "/config")
                break
            except OSError:
                if bridge.poll() is not None or time.monotonic() > deadline:
                    bridge.kill()
                    print(bridge.communicate()[0])
                    sys.exit("FAIL  the bridge did not serve the GUI")
                time.sleep(0.1)
        time.sleep(1.5)   # let the aircraft settle on its wheels
        check_server(client)
        check_flight(client)
        check("the bridge still runs", bridge.poll() is None)
    finally:
        bridge.kill()
        bridge.communicate()

    print(f"\n{failures} check(s) failed" if failures else "\nAll GUI checks passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
