"""Web server for the flight simulator GUI (gui/), run inside jsbsim_bridge.py.

Standard library only:
  GET  /            the GUI (static files from gui/)
  GET  /config      what doesn't change during a flight (aircraft, field, pilot)
  GET  /stream      Server-Sent Events, one JSON state per bridge cycle
  POST /cmd         {"cmd": "reset"} or {"cmd": "wind", "value": "light"}

The HTTP side runs on its own threads. It never touches JSBSim: the bridge loop
hands it finished states with publish() and collects commands with
take_commands(), so everything that changes the flight happens in that loop.

Local only. It binds to 127.0.0.1 and checks the Host and Origin headers, so a
web page open in the same browser can neither read the stream nor send commands.
"""
import json
import math
import os
import queue
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

GUI_DIR = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "gui"))
DEFAULT_PORT = 5770
MAX_COMMAND_BYTES = 1024
FT_TO_M = 0.3048

# Spelled out rather than taken from mimetypes: that reads the Windows registry,
# where .js is often text/plain, and browsers refuse such a module script.
CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".jpg": "image/jpeg",
    ".glb": "model/gltf-binary",
}


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    # Nagle plus delayed ACKs would hold small stream messages back for 40 ms.
    disable_nagle_algorithm = True

    def log_message(self, *_):
        pass  # the bridge's console is for flight status

    @property
    def gui(self):
        return self.server.gui

    def _reply(self, status, body=b"", content_type="text/plain; charset=utf-8"):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def _is_local(self):
        """Refuses other sites' pages (Origin) and DNS rebinding (Host)."""
        hosts = self.gui.allowed_hosts
        origin = self.headers.get("Origin")
        return (self.headers.get("Host") in hosts
                and (origin is None or origin in {f"http://{h}" for h in hosts}))

    def do_GET(self):
        if not self._is_local():
            return self._reply(403, b"local use only")
        path = self.path.split("?", 1)[0]
        if path == "/config":
            return self._reply(200, json.dumps(self.gui.config).encode(), CONTENT_TYPES[".json"])
        if path == "/stream":
            return self._stream()
        return self._static(path)

    def _static(self, path):
        full = os.path.realpath(os.path.join(GUI_DIR, path.lstrip("/") or "index.html"))
        content_type = CONTENT_TYPES.get(os.path.splitext(full)[1].lower())
        if not full.startswith(GUI_DIR + os.sep) or content_type is None or not os.path.isfile(full):
            return self._reply(404, b"not found")
        with open(full, "rb") as f:
            self._reply(200, f.read(), content_type)

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        seen = 0
        try:
            while True:
                seen, message = self.gui.wait_for_state(seen, timeout=1.0)
                if self.gui.stopping:
                    return
                # A comment line while nothing happens: it notices a closed tab.
                self.wfile.write(message if message else b":\n\n")
        except OSError:
            pass  # the browser went away

    def do_POST(self):
        if not self._is_local():
            return self._reply(403, b"local use only")
        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            length = -1
        if self.path != "/cmd" or not 0 < length <= MAX_COMMAND_BYTES:
            self.close_connection = True  # the body stays unread
            return self._reply(400, b"bad request")
        try:
            command = json.loads(self.rfile.read(length))
        except ValueError:
            command = None
        if not self.gui.submit(command):
            return self._reply(400, b"unknown command")
        return self._reply(204)


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows SO_REUSEADDR lets a second bridge share the port silently.
    allow_reuse_address = os.name != "nt"


class SimGui:
    def __init__(self, config, wind_levels, port=DEFAULT_PORT, host="127.0.0.1"):
        self.config = config
        self.wind_levels = tuple(wind_levels)
        self.stopping = False
        self._commands = queue.Queue(maxsize=32)
        self._changed = threading.Condition()
        self._message = b""
        self._count = 0
        self._server = _Server((host, port), _Handler)
        self._server.gui = self
        self.port = self._server.server_address[1]
        self.allowed_hosts = {f"{name}:{self.port}" for name in ("127.0.0.1", "localhost")}
        self.url = f"http://{host}:{self.port}/"
        self._thread = threading.Thread(target=self._server.serve_forever, name="sim-gui", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        with self._changed:
            self.stopping = True
            self._changed.notify_all()
        self._server.shutdown()
        self._server.server_close()

    def publish(self, state):
        """The newest state; a slow client skips states instead of lagging behind."""
        message = b"data: " + json.dumps(state, separators=(",", ":")).encode() + b"\n\n"
        with self._changed:
            self._message = message
            self._count += 1
            self._changed.notify_all()

    def wait_for_state(self, seen, timeout):
        """(count, message) once there is one newer than `seen`, else (seen, None)."""
        with self._changed:
            if not self._changed.wait_for(lambda: self._count != seen or self.stopping, timeout):
                return seen, None
            return self._count, self._message

    def submit(self, command):
        """Queues a command from the browser; False if it isn't a valid one."""
        if not isinstance(command, dict):
            return False
        name, value = command.get("cmd"), command.get("value")
        if name == "wind":
            if value not in self.wind_levels:
                return False
        elif name != "reset":
            return False
        try:
            self._commands.put_nowait((name, value))
        except queue.Full:
            return False
        return True

    def take_commands(self):
        commands = []
        while True:
            try:
                commands.append(self._commands.get_nowait())
            except queue.Empty:
                return commands


class FieldFrame:
    """Turns JSBSim's position and heading into the GUI's flying field: metres
    along the start heading and to its right, from the start point.

    Flat-earth, which is exact enough at the distances an RC model is visible.
    """

    def __init__(self, lat_deg, lon_deg, heading_deg):
        self.lat_deg = lat_deg
        self.lon_deg = lon_deg
        self.heading = math.radians(heading_deg)
        self.cos = math.cos(self.heading)
        self.sin = math.sin(self.heading)
        # WGS-84 radii of curvature at the start point.
        a, e2 = 6378137.0, 6.69437999014e-3
        lat = math.radians(lat_deg)
        w = math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
        self.m_per_rad_north = a * (1.0 - e2) / w ** 3
        self.m_per_rad_east = a / w * math.cos(lat)

    def rotate(self, north, east):
        """A north/east vector as (along, right)."""
        return north * self.cos + east * self.sin, east * self.cos - north * self.sin

    def position(self, lat_deg, lon_deg):
        return self.rotate(math.radians(lat_deg - self.lat_deg) * self.m_per_rad_north,
                           math.radians(lon_deg - self.lon_deg) * self.m_per_rad_east)


def gui_state(fdm, frame, environment, throttle, fc_link, resets, reset_reason):
    """One state for the browser. Rounded: JSON digits cost more than they add."""
    get = fdm.get_property_value
    along, right = frame.position(get("position/lat-geod-deg"), get("position/long-gc-deg"))
    v_along, v_right = frame.rotate(get("velocities/v-north-fps"), get("velocities/v-east-fps"))
    w_along, w_right = frame.rotate(get("atmosphere/wind-north-fps"), get("atmosphere/wind-east-fps"))
    battery = environment.battery
    return {
        "t": round(fdm.get_sim_time(), 4),
        # Along the runway, right of it, up from the ground (CG height).
        "pos": [round(along, 4), round(right, 4), round(get("position/h-agl-ft") * FT_TO_M, 4)],
        "vel": [round(v_along * FT_TO_M, 3), round(v_right * FT_TO_M, 3),
                round(-get("velocities/v-down-fps") * FT_TO_M, 3)],
        # Roll, pitch, and yaw from the runway heading, radians.
        "att": [round(get("attitude/phi-rad"), 5), round(get("attitude/theta-rad"), 5),
                round(get("attitude/psi-rad") - frame.heading, 5)],
        "wind": [round(w_along * FT_TO_M, 2), round(w_right * FT_TO_M, 2)],
        "windLevel": environment.wind_level,
        "ias": round(get("velocities/vc-kts") * 0.514444, 2),
        "g": round(-get("accelerations/n-pilot-z-norm"), 2),
        "thr": round(throttle, 3),
        "rpm": round(get("propulsion/engine/propeller-rpm")),
        "amps": round(max(0.0, get("propulsion/engine/current-amperes")), 1),
        "volts": None if battery is None else round(battery.open_circuit_v(), 2),
        "soc": None if battery is None else round(battery.soc, 3),
        # Surface angles, radians: + is trailing edge down, rudder + is
        # trailing edge left.
        "surf": [round(get("fcs/left-aileron-pos-rad"), 3), round(get("fcs/right-aileron-pos-rad"), 3),
                 round(get("fcs/elevator-pos-rad"), 3), round(get("fcs/rudder-pos-rad"), 3)],
        "fc": fc_link,
        "resets": resets,
        "why": reset_reason,
    }
