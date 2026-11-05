#!/usr/bin/env python3
"""
Feed a USB joystick/gamepad into Wingflight SITL as RC input, with a small
GUI for binding joystick axes/buttons/hats to RC channels.

Wingflight SITL (TARGET=SITL) defaults to FEATURE_RX_MSP, i.e. it expects RC
data over MSP (MSP_SET_RAW_RC) on its TCP MSP port (see
tests/sitl-rc-check.ps1 for the same transport used by the RC test script).
This tool opens that same connection and streams live joystick state as RC
channels, continuously, instead of a scripted test sequence.

Requires: pygame (`pip install pygame`), used for both joystick input (SDL2)
and the mapping GUI. See docs/joystick-rc.md for the
full setup guide.
"""

import argparse
import json
import math
import os
import select
import socket
import sys
import threading
import time

# Keep reading the joystick while another window (FlightGear, the
# configurator) has focus; SDL drops joystick input for unfocused windows by
# default. Must be set before pygame/SDL initializes.
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

try:
    import pygame
except ImportError:
    sys.exit("This tool requires pygame. Install it with: pip install pygame")

# --- MSP v1 protocol (matches tests/sitl-rc-check.ps1) --------------------

MSP_API_VERSION = 1
MSP_SET_RAW_RC = 200

# RC channel order sent to the firmware MUST match the payload index that
# rxConfig()->rcmap resolves to for SITL's default rcmap ("AETR1234", see
# parseRcChannels() in src/main/rx/rx.c): payload[0]=Roll(A), [1]=Pitch(E),
# [2]=Throttle(T), [3]=Yaw(R), [4..]=AUX1.. Sending channels in any other
# order will scramble Throttle/Yaw/AUX1 on the firmware side.
CHANNEL_NAMES = ["Roll", "Pitch", "Throttle", "Yaw"] + [f"AUX{i}" for i in range(1, 15)]
DEFAULT_CHANNEL_COUNT = 8
MAX_CHANNEL_COUNT = len(CHANNEL_NAMES)

DEFAULT_US = {"Roll": 1500, "Pitch": 1500, "Throttle": 1000, "Yaw": 1500}


def default_us_for(name):
    return DEFAULT_US.get(name, 1500)


def send_msp(sock, cmd, payload=b""):
    length = len(payload)
    checksum = length ^ cmd
    for b in payload:
        checksum ^= b
    frame = bytes([0x24, 0x4D, 0x3C, length, cmd]) + payload + bytes([checksum & 0xFF])
    sock.sendall(frame)


def recv_msp(sock, timeout=1.0):
    """Blocking read of one MSP v1 response frame ($M> or $M!). None on timeout."""
    sock.settimeout(timeout)
    buf = bytearray()
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            idx = buf.find(b"$M")
            if idx != -1 and len(buf) >= idx + 5 and buf[idx + 2] in (0x3E, 0x21):
                length = buf[idx + 3]
                end = idx + 5 + length + 1
                if len(buf) >= end:
                    cmd = buf[idx + 4]
                    payload = bytes(buf[idx + 5:idx + 5 + length])
                    return cmd, payload
            elif idx != -1:
                del buf[:idx + 2]
                continue
            chunk = sock.recv(256)
            if not chunk:
                return None
            buf.extend(chunk)
    except socket.timeout:
        return None
    return None


def try_connect(host, port_candidates, explicit_port, timeout=0.5):
    """Try to open a persistent MSP TCP connection, verified with MSP_API_VERSION."""
    ports = [explicit_port] if explicit_port else list(port_candidates)
    for port in ports:
        try:
            sock = socket.create_connection((host, port), timeout=timeout)
        except OSError:
            continue
        try:
            send_msp(sock, MSP_API_VERSION)
            resp = recv_msp(sock, timeout=timeout)
            if resp is not None:
                sock.settimeout(None)
                return sock, port
            sock.close()
        except OSError:
            try:
                sock.close()
            except OSError:
                pass
    return None, 0


class MspLink(threading.Thread):
    """Owns the SITL MSP socket: (re)connects and streams RC frames.

    Runs off the GUI thread because connecting blocks: a refused or silent
    candidate port costs up to the connect/MSP timeout each attempt, which
    froze the GUI (and joystick polling) for ~1 s out of every second.
    """

    def __init__(self, host, port_candidates, explicit_port, rate, neutral):
        super().__init__(daemon=True)
        self.host = host
        self.port_candidates = port_candidates
        self.explicit_port = explicit_port
        self.interval = 1.0 / rate
        self.neutral = list(neutral)
        self.outputs = list(neutral)
        self.port = 0
        self.frames_sent = 0
        self.last_error = None
        self.lock = threading.Lock()
        self.stop_event = threading.Event()

    def set_outputs(self, outputs):
        with self.lock:
            self.outputs = list(outputs)

    @property
    def connected(self):
        return self.port != 0

    def stop(self):
        self.stop_event.set()
        self.join(timeout=2.0)

    def run(self):
        sock = None
        next_send = time.monotonic()
        while not self.stop_event.is_set():
            if sock is None:
                sock, port = try_connect(self.host, self.port_candidates, self.explicit_port)
                if sock is None:
                    self.stop_event.wait(1.0)
                    continue
                sock.settimeout(0.5)
                self.port = port
                self.last_error = None
                print(f"[joystick-rc] Connected to SITL MSP on {self.host}:{port}")
            try:
                # discard replies so SITL's send buffer never fills up
                while select.select([sock], [], [], 0)[0]:
                    if not sock.recv(4096):
                        raise OSError("connection closed")
                with self.lock:
                    outputs = self.outputs
                send_msp(sock, MSP_SET_RAW_RC, pack_channels(outputs))
                self.frames_sent += 1
            except OSError as exc:
                self.last_error = str(exc) or exc.__class__.__name__
                print("[joystick-rc] Lost connection to SITL, will retry")
                sock.close()
                sock = None
                self.port = 0
                continue
            next_send += self.interval
            delay = next_send - time.monotonic()
            if delay < 0:
                next_send = time.monotonic()
                delay = 0
            self.stop_event.wait(delay)

        if sock is not None:
            for _ in range(5):
                try:
                    send_msp(sock, MSP_SET_RAW_RC, pack_channels(self.neutral))
                except OSError:
                    break
                time.sleep(0.02)
            sock.close()
        self.port = 0


# --- Joystick selection --------------------------------------------------------

def open_all_joysticks():
    joysticks = []
    for i in range(pygame.joystick.get_count()):
        j = pygame.joystick.Joystick(i)
        j.init()
        joysticks.append(j)
    return joysticks


def describe_joystick(i, j):
    return (f"[{i}] {j.get_name()} (axes={j.get_numaxes()} buttons={j.get_numbuttons()} "
            f"hats={j.get_numhats()} guid={j.get_guid()})")


def select_joystick(joysticks, spec, saved_name):
    """Pick a device index from --joystick (index or name substring) or the saved mapping.

    Returns the index, or raises SystemExit with the device list when the
    request can't be matched.
    """
    listing = "\n".join(describe_joystick(i, j) for i, j in enumerate(joysticks))
    if spec is not None:
        if spec.isdigit():
            idx = int(spec)
            if idx < len(joysticks):
                return idx
            sys.exit(f"--joystick {idx}: no such device. Detected:\n{listing}")
        matches = [i for i, j in enumerate(joysticks) if spec.lower() in j.get_name().lower()]
        if not matches:
            sys.exit(f"--joystick '{spec}': no device name contains that. Detected:\n{listing}")
        if len(matches) > 1:
            print(f"[joystick-rc] --joystick '{spec}' matches {len(matches)} devices, using [{matches[0]}]")
        return matches[0]
    if saved_name:
        for i, j in enumerate(joysticks):
            if j.get_name() == saved_name:
                return i
        print(f"[joystick-rc] Saved mapping device '{saved_name}' not found, using [0]")
    return 0


# --- Mapping model -----------------------------------------------------------

def pack_channels(values_us):
    payload = bytearray()
    for v in values_us:
        v = int(max(1000, min(2000, round(v))))
        payload += v.to_bytes(2, "little")
    return bytes(payload)


def read_source_value(source, joystick):
    """Return the raw value of a bound source, normalized to [-1, 1]."""
    if source is None:
        return None
    kind = source["type"]
    index = source["index"]
    # a mapping saved for a different device may reference controls this one lacks
    if kind == "axis":
        return joystick.get_axis(index) if index < joystick.get_numaxes() else None
    if kind == "button":
        if index >= joystick.get_numbuttons():
            return None
        return 1.0 if joystick.get_button(index) else -1.0
    if kind in ("hat_x", "hat_y"):
        if index >= joystick.get_numhats():
            return None
        hat = joystick.get_hat(index)
        return float(hat[0] if kind == "hat_x" else hat[1])
    return None


def compute_us(name, value):
    if value is None:
        return default_us_for(name)
    cfg = value["config"]
    raw = value["raw"]
    if cfg.get("invert"):
        raw = -raw
    deadband = cfg.get("deadband", 0.0)
    if abs(raw) < deadband:
        raw = 0.0
    if raw >= 0:
        us = 1500 + raw * (2000 - 1500)
    else:
        us = 1500 + raw * (1500 - 1000)
    return max(1000, min(2000, us))


def source_label(source):
    if source is None:
        return "-- unassigned --"
    kind = source["type"]
    if kind == "axis":
        return f"Axis {source['index']}" + (" (inv)" if source.get("invert") else "")
    if kind == "button":
        return f"Button {source['index']}"
    if kind == "hat_x":
        return f"Hat {source['index']} X"
    if kind == "hat_y":
        return f"Hat {source['index']} Y"
    return "?"


def load_mapping(path, channel_names):
    """Return (mapping, saved joystick name or None)."""
    mapping = {name: None for name in channel_names}
    saved_name = None
    if path and os.path.isfile(path):
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        saved_name = data.get("joystick_name")
        for ch in data.get("channels", []):
            if ch.get("name") in mapping:
                mapping[ch["name"]] = ch.get("source")
    return mapping, saved_name


def save_mapping(path, channel_names, mapping, joystick_name):
    data = {
        "joystick_name": joystick_name,
        "channels": [{"name": name, "source": mapping[name]} for name in channel_names],
    }
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)


# --- GUI ---------------------------------------------------------------------

BIND_AXIS_THRESHOLD = 0.5

# Palette. Everything the UI draws picks a colour from here, so the whole
# window stays visually consistent (and is tweakable in one place).
C_BG = (17, 19, 25)
C_PANEL = (26, 29, 37)
C_ROW = (30, 34, 43)
C_ROW_ALT = (26, 30, 38)
C_ROW_SEL = (39, 46, 61)
C_BORDER = (48, 54, 68)
C_TRACK = (22, 25, 32)
C_TEXT = (231, 235, 243)
C_TEXT_DIM = (142, 151, 169)
C_TEXT_FAINT = (98, 106, 124)
C_ACCENT = (88, 152, 240)
C_GOOD = (74, 190, 134)
C_WARN = (233, 177, 73)
C_BAD = (226, 98, 98)

# Button styles: (fill, fill when hovered, label colour, border or None)
BUTTON_STYLES = {
    "primary": ((48, 100, 180), (64, 126, 220), (240, 246, 255), None),
    "ghost": ((38, 43, 55), (54, 62, 78), (208, 216, 231), C_BORDER),
    "danger": ((118, 50, 50), (154, 66, 66), (250, 232, 232), None),
    "listen": ((206, 152, 50), (226, 172, 66), (26, 22, 10), None),
    "on": ((176, 70, 70), (200, 90, 90), (255, 238, 238), None),
    "off": ((34, 38, 49), (48, 54, 68), (120, 128, 146), C_BORDER),
}

TOAST_SECONDS = 4.0
FLASH_SECONDS = 1.2

WIDTH = 920
MARGIN = 24
ROW_H = 38
HEADER_H = 96
STRIP_H = 46
COLHEAD_H = 24
FOOTER_H = 74


def mapping_signature(mapping, channel_names):
    """Comparable snapshot of the mapping, for the unsaved-changes indicator."""
    return json.dumps([mapping[n] for n in channel_names], sort_keys=True)


def source_key(source):
    """Identity of a bound control, for spotting two channels on one control."""
    if source is None:
        return None
    return (source["type"], source["index"])


def source_available(source, joystick):
    """False when a (saved) binding points at a control this device doesn't have."""
    if source is None:
        return True
    index = source["index"]
    kind = source["type"]
    if kind == "axis":
        return index < joystick.get_numaxes()
    if kind == "button":
        return index < joystick.get_numbuttons()
    if kind in ("hat_x", "hat_y"):
        return index < joystick.get_numhats()
    return False


def missing_sources(mapping, channel_names, joystick):
    return [n for n in channel_names if not source_available(mapping[n], joystick)]


def duplicate_channels(mapping, channel_names):
    """Channel names whose control is also bound to another channel."""
    seen = {}
    for name in channel_names:
        key = source_key(mapping[name])
        if key is not None:
            seen.setdefault(key, []).append(name)
    dupes = set()
    for names in seen.values():
        if len(names) > 1:
            dupes.update(names)
    return dupes


# --- drawing helpers ---------------------------------------------------------

def blit_text(surf, font, text, color, x, y, align="left"):
    """Draw text with `y` as its vertical centre. Returns the blitted rect."""
    img = font.render(text, True, color)
    rect = img.get_rect()
    rect.centery = y
    if align == "right":
        rect.right = x
    elif align == "center":
        rect.centerx = x
    else:
        rect.left = x
    surf.blit(img, rect)
    return rect


def fit_text(font, text, max_w):
    """Ellipsize `text` so it fits in `max_w` pixels (device names get long)."""
    if font.size(text)[0] <= max_w:
        return text
    while text and font.size(text + "...")[0] > max_w:
        text = text[:-1]
    return text + "..."


def draw_button(surf, font, rect, label, style, mouse, enabled=True):
    fill, fill_hot, fg, border = BUTTON_STYLES[style]
    hot = enabled and rect.collidepoint(mouse)
    if not enabled:
        fill, fg = C_ROW_ALT, C_TEXT_FAINT
    pygame.draw.rect(surf, fill_hot if hot else fill, rect, border_radius=5)
    if border is not None:
        pygame.draw.rect(surf, border, rect, width=1, border_radius=5)
    blit_text(surf, font, label, fg, rect.centerx, rect.centery, align="center")
    return hot


def draw_chip(surf, font, x, y, text, color, dot=None):
    """A pill-shaped status chip at (x, vertical centre y). Returns its width."""
    pad = 9
    dot_w = 14 if dot is not None else 0
    w = pad * 2 + dot_w + font.size(text)[0]
    rect = pygame.Rect(x, y - 11, w, 22)
    pygame.draw.rect(surf, C_PANEL, rect, border_radius=11)
    pygame.draw.rect(surf, C_BORDER, rect, width=1, border_radius=11)
    if dot is not None:
        pygame.draw.circle(surf, dot, (x + pad + 4, y), 4)
    blit_text(surf, font, text, color, x + pad + dot_w, y)
    return w


def draw_channel_bar(surf, rect, us, unipolar, active):
    """Horizontal 1000-2000 us bar. Throttle fills from the left, everything
    else from the centre, so a centred stick reads as centred at a glance."""
    pygame.draw.rect(surf, C_TRACK, rect, border_radius=4)
    frac = max(0.0, min(1.0, (us - 1000) / 1000.0))
    fill = (128, 182, 250) if active else (72, 84, 104)
    if unipolar:
        w = int(rect.w * frac)
        if w > 0:
            pygame.draw.rect(surf, fill, (rect.x, rect.y, w, rect.h), border_radius=4)
    else:
        mid = rect.x + rect.w // 2
        w = int(rect.w * abs(frac - 0.5))
        if w > 0:
            x = mid if frac >= 0.5 else mid - w
            pygame.draw.rect(surf, fill, (x, rect.y, w, rect.h), border_radius=4)
        pygame.draw.line(surf, (90, 98, 118), (mid, rect.y + 1), (mid, rect.bottom - 2))
    pygame.draw.rect(surf, C_BORDER, rect, width=1, border_radius=4)


def build_layout(channel_names):
    """All rectangles for one window size, derived from the channel count so the
    window grows with --channels instead of running rows off the bottom."""
    n = len(channel_names)
    colhead_y = HEADER_H + 14 + STRIP_H + 16
    rows_top = colhead_y + COLHEAD_H
    height = rows_top + n * ROW_H + 14 + FOOTER_H
    lay = {
        "size": (WIDTH, height),
        "header": pygame.Rect(0, 0, WIDTH, HEADER_H),
        "strip": pygame.Rect(MARGIN, HEADER_H + 14, WIDTH - 2 * MARGIN, STRIP_H),
        "colhead_y": colhead_y,
        "footer": pygame.Rect(0, height - FOOTER_H, WIDTH, FOOTER_H),
        "joy_prev": pygame.Rect(WIDTH - MARGIN - 66, 26, 30, 26),
        "joy_next": pygame.Rect(WIDTH - MARGIN - 30, 26, 30, 26),
        # column geometry, shared by the headings and every row
        "col": {"name": MARGIN + 4, "bar_x": 128, "bar_w": 286,
                "value": 478, "source": 496, "source_w": 162},
        "rows": {},
    }
    y = rows_top
    for name in channel_names:
        cy = y + ROW_H // 2
        lay["rows"][name] = {
            "full": pygame.Rect(MARGIN, y + 2, WIDTH - 2 * MARGIN, ROW_H - 4),
            "bar": pygame.Rect(128, cy - 7, 286, 14),
            "bind": pygame.Rect(668, cy - 13, 72, 26),
            "invert": pygame.Rect(748, cy - 13, 62, 26),
            "clear": pygame.Rect(818, cy - 13, 78, 26),
        }
        y += ROW_H
    fy = lay["footer"].y + 22
    lay["save"] = pygame.Rect(MARGIN, fy, 104, 30)
    lay["load"] = pygame.Rect(MARGIN + 112, fy, 104, 30)
    lay["quit"] = pygame.Rect(WIDTH - MARGIN - 104, fy, 104, 30)
    return lay


def run(args):
    pygame.init()
    pygame.joystick.init()

    joysticks = open_all_joysticks()
    if not joysticks:
        sys.exit("No joystick/gamepad detected. Plug one in and try again.")
    if args.list_joysticks:
        for i, j in enumerate(joysticks):
            print(describe_joystick(i, j))
        return

    channel_names = CHANNEL_NAMES[: args.channels]
    mapping, saved_name = load_mapping(args.mapping, channel_names)
    joy_index = select_joystick(joysticks, args.joystick, saved_name)
    joystick = joysticks[joy_index]
    current_id = (joystick.get_guid(), joystick.get_name())
    print(f"[joystick-rc] Using {describe_joystick(joy_index, joystick)}")

    lay = build_layout(channel_names)
    screen = pygame.display.set_mode(lay["size"])
    pygame.display.set_caption("Wingflight SITL - Joystick RC Bridge")
    ui = pygame.font.SysFont("segoeui,dejavusans,arial", 15)
    ui_bold = pygame.font.SysFont("segoeui,dejavusans,arial", 15, bold=True)
    title_font = pygame.font.SysFont("segoeui,dejavusans,arial", 20, bold=True)
    small = pygame.font.SysFont("segoeui,dejavusans,arial", 13)
    mono = pygame.font.SysFont("consolas,dejavusansmono,couriernew,monospace", 15)
    clock = pygame.time.Clock()

    port_candidates = [int(p) for p in args.port_candidates.split(",") if p]
    link = MspLink(args.host, port_candidates, args.port, args.rate,
                   [default_us_for(n) for n in channel_names])
    link.start()

    bind_channel = None
    bind_initial = None
    bind_hint = ""
    bind_progress = 0.0
    selected = channel_names[0]
    flash = {}                       # channel -> time its green confirm flash expires
    toast = None                     # (text, colour, expiry)
    saved_state = mapping_signature(mapping, channel_names)

    def notify(text, color=C_TEXT_DIM, log=True):
        """The one place user feedback goes: the on-screen strip *and* stdout.

        Everything this tool did used to be reported on stdout only, which is
        invisible to someone looking at the window."""
        nonlocal toast
        toast = (text, color, time.monotonic() + TOAST_SECONDS)
        if log:
            print(f"[joystick-rc] {text}")

    def warn_about_device(prefix=""):
        missing = missing_sources(mapping, channel_names, joystick)
        if missing:
            shown = ", ".join(missing[:4]) + ("..." if len(missing) > 4 else "")
            notify(f"{prefix}{len(missing)} binding(s) use controls this device "
                   f"does not have: {shown}", C_WARN)
            return True
        return False

    def switch_joystick(new_index):
        nonlocal joy_index, joystick, current_id, bind_channel
        joy_index = new_index % len(joysticks)
        joystick = joysticks[joy_index]
        current_id = (joystick.get_guid(), joystick.get_name())
        bind_channel = None
        print(f"[joystick-rc] Using {describe_joystick(joy_index, joystick)}")
        if not warn_about_device(f"{joystick.get_name()}: "):
            notify(f"Using {joystick.get_name()}", C_TEXT_DIM, log=False)

    def start_bind(name):
        nonlocal bind_channel, bind_initial, bind_hint, selected
        selected = name
        bind_channel = name
        bind_hint = ""
        bind_initial = {
            "axes": [joystick.get_axis(i) for i in range(joystick.get_numaxes())],
            "buttons": [joystick.get_button(i) for i in range(joystick.get_numbuttons())],
            "hats": [joystick.get_hat(i) for i in range(joystick.get_numhats())],
        }

    def finish_bind(name, source):
        nonlocal bind_channel
        mapping[name] = source
        bind_channel = None
        flash[name] = time.monotonic() + FLASH_SECONDS
        dupes = duplicate_channels(mapping, channel_names)
        if name in dupes:
            others = ", ".join(sorted(dupes - {name}))
            notify(f"{name} bound to {source_label(source)} - also driving {others}", C_WARN)
        else:
            notify(f"{name} bound to {source_label(source)}", C_GOOD)

    def clear_channel(name):
        nonlocal bind_channel
        if mapping[name] is None:
            notify(f"{name} is already unassigned", C_TEXT_DIM, log=False)
            return
        mapping[name] = None
        if bind_channel == name:
            bind_channel = None
        notify(f"{name} cleared - now holds {default_us_for(name)} us", C_TEXT_DIM)

    def toggle_invert(name):
        source = mapping[name]
        if source is None:
            notify(f"{name} has nothing to invert - bind a control first", C_WARN, log=False)
            return
        source["invert"] = not source.get("invert", False)
        notify(f"{name} invert {'ON' if source['invert'] else 'off'}", C_TEXT_DIM)

    def do_save():
        nonlocal saved_state
        try:
            save_mapping(args.mapping, channel_names, mapping, joystick.get_name())
        except OSError as exc:
            notify(f"Save failed: {exc}", C_BAD)
            return
        saved_state = mapping_signature(mapping, channel_names)
        bound = sum(1 for n in channel_names if mapping[n])
        notify(f"Saved {bound} binding(s) to {os.path.basename(args.mapping)}", C_GOOD)

    def do_load():
        nonlocal mapping, saved_state, bind_channel
        if not os.path.isfile(args.mapping):
            # full path on stdout, short text on screen: the strip ellipsizes
            print(f"[joystick-rc] No mapping file at {args.mapping}")
            notify(f"No mapping file yet ({os.path.basename(args.mapping)}) - "
                   f"Save creates it", C_WARN, log=False)
            return
        try:
            loaded, _ = load_mapping(args.mapping, channel_names)
        except (OSError, ValueError) as exc:
            notify(f"Load failed: {exc}", C_BAD)
            return
        mapping = loaded
        bind_channel = None
        saved_state = mapping_signature(mapping, channel_names)
        bound = sum(1 for n in channel_names if mapping[n])
        notify(f"Loaded {bound} binding(s) from {os.path.basename(args.mapping)}", C_GOOD)
        warn_about_device()

    def move_selection(delta):
        nonlocal selected
        selected = channel_names[(channel_names.index(selected) + delta) % len(channel_names)]

    warn_about_device()

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type in (pygame.JOYDEVICEADDED, pygame.JOYDEVICEREMOVED):
                # hotplug: re-enumerate, staying on the same device if it's still there
                new_list = open_all_joysticks()
                if len(new_list) != len(joysticks) or event.type == pygame.JOYDEVICEREMOVED:
                    joysticks = new_list
                    if not joysticks:
                        print("[joystick-rc] All joysticks removed")
                        running = False
                        break
                    same = [i for i, j in enumerate(joysticks)
                            if (j.get_guid(), j.get_name()) == current_id]
                    switch_joystick(same[0] if same else 0)
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    if bind_channel is not None:
                        notify(f"Bind cancelled for {bind_channel}", C_TEXT_DIM, log=False)
                        bind_channel = None
                elif bind_channel is not None:
                    pass  # while listening, only Esc or the control itself does anything
                elif event.key == pygame.K_UP:
                    move_selection(-1)
                elif event.key == pygame.K_DOWN:
                    move_selection(1)
                elif event.key in (pygame.K_RETURN, pygame.K_KP_ENTER, pygame.K_SPACE, pygame.K_b):
                    start_bind(selected)
                elif event.key in (pygame.K_DELETE, pygame.K_BACKSPACE):
                    clear_channel(selected)
                elif event.key == pygame.K_i:
                    toggle_invert(selected)
                elif event.key in (pygame.K_LEFTBRACKET, pygame.K_PAGEUP):
                    switch_joystick(joy_index - 1)
                elif event.key in (pygame.K_RIGHTBRACKET, pygame.K_PAGEDOWN):
                    switch_joystick(joy_index + 1)
                elif event.key == pygame.K_F2:
                    do_save()
                elif event.key == pygame.K_F3:
                    do_load()
                elif event.key == pygame.K_q and (event.mod & pygame.KMOD_CTRL):
                    running = False
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                pos = event.pos
                if lay["quit"].collidepoint(pos):
                    running = False
                elif lay["joy_prev"].collidepoint(pos) and len(joysticks) > 1:
                    switch_joystick(joy_index - 1)
                elif lay["joy_next"].collidepoint(pos) and len(joysticks) > 1:
                    switch_joystick(joy_index + 1)
                elif lay["save"].collidepoint(pos):
                    do_save()
                elif lay["load"].collidepoint(pos):
                    do_load()
                else:
                    for name, row in lay["rows"].items():
                        if not row["full"].collidepoint(pos):
                            continue
                        selected = name
                        if row["bind"].collidepoint(pos):
                            if bind_channel == name:
                                bind_channel = None
                                notify(f"Bind cancelled for {name}", C_TEXT_DIM, log=False)
                            else:
                                start_bind(name)
                        elif row["clear"].collidepoint(pos):
                            clear_channel(name)
                        elif row["invert"].collidepoint(pos):
                            toggle_invert(name)
                        break

        # --- live bind capture: move a control to bind it to bind_channel -----
        if bind_channel is None:
            bind_hint, bind_progress = "", 0.0
        else:
            best_axis, best_delta = None, 0.0
            for i in range(joystick.get_numaxes()):
                delta = abs(joystick.get_axis(i) - bind_initial["axes"][i])
                if delta > best_delta:
                    best_axis, best_delta = i, delta
            if best_delta > BIND_AXIS_THRESHOLD:
                finish_bind(bind_channel,
                            {"type": "axis", "index": best_axis, "invert": False, "deadband": 0.02})
            else:
                # show that the axis is seen even before it moves far enough to bind
                bind_hint = f"axis {best_axis}" if best_delta > 0.08 else ""
                bind_progress = min(1.0, best_delta / BIND_AXIS_THRESHOLD)
                for i in range(joystick.get_numbuttons()):
                    if joystick.get_button(i) and not bind_initial["buttons"][i]:
                        finish_bind(bind_channel, {"type": "button", "index": i})
                        break
            if bind_channel is not None:
                for i in range(joystick.get_numhats()):
                    hat = joystick.get_hat(i)
                    prev = bind_initial["hats"][i]
                    if hat[0] != prev[0] and hat[0] != 0:
                        finish_bind(bind_channel, {"type": "hat_x", "index": i})
                        break
                    if hat[1] != prev[1] and hat[1] != 0:
                        finish_bind(bind_channel, {"type": "hat_y", "index": i})
                        break

        # --- compute channel outputs; the link thread sends the latest set ----
        outputs, raws = [], []
        for name in channel_names:
            source = mapping[name]
            raw = read_source_value(source, joystick)
            raws.append(raw)
            outputs.append(compute_us(name, None if raw is None else {"raw": raw, "config": source}))
        link.set_outputs(outputs)

        # --- draw -------------------------------------------------------------
        now = time.monotonic()
        mouse = pygame.mouse.get_pos()
        dupes = duplicate_channels(mapping, channel_names)
        is_dirty = mapping_signature(mapping, channel_names) != saved_state
        col = lay["col"]
        screen.fill(C_BG)

        # header: device, link health, mapping file
        pygame.draw.rect(screen, C_PANEL, lay["header"])
        pygame.draw.line(screen, C_BORDER, (0, HEADER_H - 1), (WIDTH, HEADER_H - 1))
        blit_text(screen, title_font,
                  fit_text(title_font, joystick.get_name(), WIDTH - 2 * MARGIN - 200),
                  C_TEXT, MARGIN, 39)
        blit_text(screen, small, f"device {joy_index + 1} of {len(joysticks)}",
                  C_TEXT_FAINT, lay["joy_prev"].x - 10, 39, align="right")
        for key, label in (("joy_prev", "<"), ("joy_next", ">")):
            draw_button(screen, ui_bold, lay[key], label, "ghost", mouse,
                        enabled=len(joysticks) > 1)

        port = link.port
        if port:
            conn_text = f"MSP {args.host}:{port} - {args.rate:g} Hz - {link.frames_sent} frames sent"
            conn_color, dot = C_TEXT_DIM, C_GOOD
        else:
            target = str(args.port) if args.port else "/".join(str(p) for p in port_candidates)
            conn_text = f"MSP {args.host}:{target} - waiting for SITL, retrying"
            if link.last_error:
                conn_text += f" ({link.last_error})"
            conn_color, dot = C_WARN, C_BAD
        x = MARGIN
        x += draw_chip(screen, small, x, 71, fit_text(small, conn_text, 400), conn_color, dot) + 8
        x += draw_chip(screen, small, x, 71,
                       f"{joystick.get_numaxes()} axes - {joystick.get_numbuttons()} buttons - "
                       f"{joystick.get_numhats()} hats", C_TEXT_DIM) + 8
        draw_chip(screen, small, x, 71,
                  os.path.basename(args.mapping) + (" - unsaved changes" if is_dirty else " - saved"),
                  C_WARN if is_dirty else C_TEXT_DIM,
                  C_WARN if is_dirty else C_TEXT_FAINT)

        # status strip: bind prompt > latest message > keyboard hints
        strip = lay["strip"]
        if bind_channel is not None:
            pulse = 0.5 + 0.5 * math.sin(now * 6.0)
            edge = (int(120 + 113 * pulse), int(86 + 91 * pulse), int(30 + 43 * pulse))
            pygame.draw.rect(screen, (46, 40, 24), strip, border_radius=6)
            pygame.draw.rect(screen, edge, strip, width=2, border_radius=6)
            head = f"Binding {bind_channel}"
            blit_text(screen, ui_bold, head, C_WARN, strip.x + 16, strip.centery)
            blit_text(screen, ui, "move an axis fully, press a button, or tap a hat - Esc cancels",
                      C_TEXT, strip.x + 16 + ui_bold.size(head)[0] + 16, strip.centery)
            if bind_hint:
                track = pygame.Rect(strip.right - 150, strip.centery - 6, 132, 12)
                pygame.draw.rect(screen, C_TRACK, track, border_radius=6)
                pygame.draw.rect(screen, C_WARN,
                                 (track.x, track.y, max(2, int(track.w * bind_progress)), track.h),
                                 border_radius=6)
                blit_text(screen, small, bind_hint, C_WARN, track.x - 10, strip.centery, align="right")
        elif toast is not None and toast[2] > now:
            text, color, _ = toast
            pygame.draw.rect(screen, C_ROW, strip, border_radius=6)
            pygame.draw.rect(screen, color, strip, width=1, border_radius=6)
            pygame.draw.rect(screen, color, (strip.x + 1, strip.y + 9, 3, strip.h - 18))
            blit_text(screen, ui, fit_text(ui, text, strip.w - 36), color, strip.x + 18, strip.centery)
        else:
            toast = None
            pygame.draw.rect(screen, C_ROW_ALT, strip, border_radius=6)
            pygame.draw.rect(screen, C_BORDER, strip, width=1, border_radius=6)
            blit_text(screen, small,
                      "bind or Enter to assign a control    arrows select    I invert    "
                      "Del clear    F2 save    F3 load    [ ] switch device",
                      C_TEXT_FAINT, strip.x + 18, strip.centery)

        # column headings
        chy = lay["colhead_y"] + COLHEAD_H // 2
        blit_text(screen, small, "CHANNEL", C_TEXT_FAINT, col["name"], chy)
        blit_text(screen, small, "OUTPUT", C_TEXT_FAINT, col["bar_x"], chy)
        blit_text(screen, small, "us", C_TEXT_FAINT, col["value"], chy, align="right")
        blit_text(screen, small, "BOUND CONTROL", C_TEXT_FAINT, col["source"], chy)
        pygame.draw.line(screen, C_BORDER, (MARGIN, lay["colhead_y"] + COLHEAD_H - 1),
                         (WIDTH - MARGIN, lay["colhead_y"] + COLHEAD_H - 1))

        for i, (name, us, raw) in enumerate(zip(channel_names, outputs, raws)):
            source = mapping[name]
            row = lay["rows"][name]
            binding = bind_channel == name
            flashing = flash.get(name, 0) > now
            available = source_available(source, joystick)

            bg = C_ROW_SEL if name == selected else (C_ROW if i % 2 == 0 else C_ROW_ALT)
            pygame.draw.rect(screen, bg, row["full"], border_radius=5)
            if binding:
                pygame.draw.rect(screen, C_WARN, row["full"], width=2, border_radius=5)
            elif flashing:
                pygame.draw.rect(screen, C_GOOD, row["full"], width=2, border_radius=5)
            elif name == selected:
                pygame.draw.rect(screen, C_BORDER, row["full"], width=1, border_radius=5)

            cy = row["full"].centery
            name_color = C_WARN if binding else (C_BAD if not available else C_TEXT)
            blit_text(screen, ui_bold, name, name_color, col["name"], cy)

            draw_channel_bar(screen, row["bar"], us,
                             unipolar=default_us_for(name) == 1000,
                             active=source is not None and available)
            us_color = C_TEXT if source is not None and available else C_TEXT_FAINT
            blit_text(screen, mono, f"{int(us)}", us_color, col["value"], cy, align="right")

            if source is None:
                blit_text(screen, ui, "unassigned", C_TEXT_FAINT, col["source"], cy)
            elif not available:
                blit_text(screen, ui, fit_text(ui, source_label(source) + " - missing",
                                               col["source_w"]), C_BAD, col["source"], cy)
            else:
                label = source_label(source) + ("  shared" if name in dupes else "")
                blit_text(screen, ui, fit_text(ui, label, col["source_w"] - 48),
                          C_WARN if name in dupes else C_TEXT_DIM, col["source"], cy)
                if raw is not None:
                    blit_text(screen, small, f"{raw:+.2f}", C_TEXT_FAINT,
                              col["source"] + col["source_w"], cy, align="right")

            draw_button(screen, small, row["bind"], "listening" if binding else "bind",
                        "listen" if binding else "primary", mouse)
            inverted = source is not None and source.get("invert")
            draw_button(screen, small, row["invert"], "invert", "on" if inverted else "off",
                        mouse, enabled=source is not None)
            draw_button(screen, small, row["clear"], "clear", "ghost", mouse,
                        enabled=source is not None)

        # footer: actions plus a one-line summary of what is still unbound
        pygame.draw.rect(screen, C_PANEL, lay["footer"])
        pygame.draw.line(screen, C_BORDER, (0, lay["footer"].y), (WIDTH, lay["footer"].y))
        draw_button(screen, ui, lay["save"], "Save (F2)", "primary" if is_dirty else "ghost", mouse)
        draw_button(screen, ui, lay["load"], "Load (F3)", "ghost", mouse)
        draw_button(screen, ui, lay["quit"], "Quit", "danger", mouse)
        unbound = [n for n in channel_names if mapping[n] is None]
        if unbound:
            shown = ", ".join(unbound[:5]) + ("..." if len(unbound) > 5 else "")
            footer_text = (f"{len(channel_names) - len(unbound)} of {len(channel_names)} channels "
                           f"bound - unbound: {shown}")
            footer_color = C_TEXT_FAINT
        else:
            footer_text = f"all {len(channel_names)} channels bound"
            footer_color = C_GOOD
        blit_text(screen, small,
                  fit_text(small, footer_text, lay["quit"].x - lay["load"].right - 40),
                  footer_color, lay["load"].right + 20, lay["save"].centery)

        pygame.display.flip()
        clock.tick(60)

    link.stop()  # sends neutral frames before closing
    pygame.quit()


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1", help="SITL MSP host (default: 127.0.0.1)")
    p.add_argument("--port", type=int, default=0, help="Explicit MSP TCP port (default: auto-detect)")
    p.add_argument("--port-candidates", default="5760,5761", help="Comma-separated ports to try when --port is 0")
    p.add_argument("--rate", type=float, default=50.0, help="RC frame send rate in Hz (default: 50)")
    p.add_argument("--joystick", default=None,
                   help="Joystick index or case-insensitive name substring, e.g. 'FrSky' "
                        "(default: the device named in the mapping file, else index 0)")
    p.add_argument("--list-joysticks", action="store_true", help="List detected joysticks and exit")
    p.add_argument("--channels", type=int, default=DEFAULT_CHANNEL_COUNT,
                    help=f"Number of RC channels to send, 4-{MAX_CHANNEL_COUNT} (default: {DEFAULT_CHANNEL_COUNT})")
    p.add_argument("--mapping", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "work", "joystick-mapping.json"),
                    help="Path to the channel-mapping JSON file (default: work/joystick-mapping.json)")
    p.add_argument("--throttle-center", action="store_true",
                   help="Throttle rests at 1500 us instead of 1000 us, unbound and in the frames sent on exit. "
                        "For bidirectional (4D) throttle, where 1000 us is full reverse and mid stick is "
                        "motor stopped (sitl/launch.ps1 sets it for such aircraft)")
    args = p.parse_args()
    args.channels = max(4, min(MAX_CHANNEL_COUNT, args.channels))
    if args.throttle_center:
        DEFAULT_US["Throttle"] = 1500
    return args


if __name__ == "__main__":
    run(parse_args())
