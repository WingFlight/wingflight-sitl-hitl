#!/usr/bin/env python
"""Decode Wingflight blackbox logs (.bbl / .bfl) into numpy arrays.

The format is Betaflight's (Wingflight's blackbox.c is a fork of it): text
header lines, then binary I (intra), P (inter), S (slow), G/H (GPS) and E
(event) frames. Everything about the field layout - names, predictors,
encodings, the frame interval - is read from each log's own header, so logs
from older firmware with other field sets decode too.

No other decoder is needed: `blackbox_decode` is a C tool that isn't on a
Windows PATH, and the `orangebox` package doesn't pip install (see
docs/blackbox-physics.md). This one is plain Python plus numpy, which the venv
already has. Decoding is about 1 s per 100k frames; decoded logs are cached as
.npz in work/cache/blackbox (--no-cache to skip), so the 131 MB multi-flight file
is only slow once.

A file can hold several logs back to back (one per arming, the Configurator's
"Save flash to file"). They are numbered from 1 in file order, as Blackbox
Explorer numbers them.

Usage:
    work/venv/Scripts/python.exe sitl/blackbox_log.py bbl_logs/YAC55_all_20260923_135842.bbl
    work/venv/Scripts/python.exe sitl/blackbox_log.py LOG.bbl --index 3 --csv out.csv

As a module:
    from blackbox_log import read_log
    log = read_log("LOG.bbl", index=3)
    log.time_s, log["gyroADC[0]"], log.headers["rc_rates"], log.slow["flightModeFlags"]
    log.gps["GPS_speed"], log.gps_at("GPS_speed", log.time_us)   # only with blackbox_log_gps on

GPS frames are only in a log when the FC had FEATURE_GPS *and* the blackbox
field `blackbox_log_gps` on (Configurator: Blackbox -> GPS). The firmware
default leaves that field off, so a GPS-equipped aircraft logs no GPS unless it
is switched on.
"""
import argparse
import os
import struct
import sys

import numpy as np

LOG_START = b"H Product:Blackbox flight data recorder by Nicholas Sherlock"
LOG_END_TEXT = b"End of log\x00"

# blackbox_fielddefs.h
PREDICT_0 = 0
PREDICT_PREVIOUS = 1
PREDICT_STRAIGHT_LINE = 2
PREDICT_AVERAGE_2 = 3
PREDICT_MINTHROTTLE = 4
PREDICT_MOTOR_0 = 5
PREDICT_INC = 6
PREDICT_HOME_COORD = 7
PREDICT_1500 = 8
PREDICT_VBATREF = 9
PREDICT_LAST_MAIN_FRAME_TIME = 10
PREDICT_MINMOTOR = 11

ENC_SIGNED_VB = 0
ENC_UNSIGNED_VB = 1
ENC_NEG_14BIT = 3
ENC_TAG8_8SVB = 6
ENC_TAG2_3S32 = 7
ENC_TAG8_4S16 = 8
ENC_NULL = 9
ENC_TAG2_3SVARIABLE = 10

EVENT_SYNC_BEEP = 0
EVENT_INFLIGHT_ADJUSTMENT = 13
EVENT_LOGGING_RESUME = 14
EVENT_DISARM = 15
EVENT_FLIGHTMODE = 30
EVENT_AIRBORNE_STATE = 52
EVENT_CUSTOM_DATA = 100
EVENT_CUSTOM_STRING = 101
EVENT_LOG_END = 255

FRAME_TYPES = b"IPSGHE"

# Cache format version: bump when the decoded output changes.
CACHE_VERSION = 3

# blackbox.c writes these as unsigned variable-byte values although they can be
# negative (altCm / 10 below the sea-level datum); read them back as int32.
GPS_SIGNED_AS_UNSIGNED = ("GPS_altitude",)


class Truncated(Exception):
    """The data ran out in the middle of a frame."""


class Stream:
    __slots__ = ("data", "pos", "end")

    def __init__(self, data, pos=0, end=None):
        self.data = data
        self.pos = pos
        self.end = len(data) if end is None else end

    def byte(self):
        if self.pos >= self.end:
            raise Truncated()
        b = self.data[self.pos]
        self.pos += 1
        return b

    def unsigned_vb(self):
        result = 0
        shift = 0
        data = self.data
        pos = self.pos
        end = self.end
        # A 32-bit value takes at most 5 bytes; more means we are decoding junk.
        for _ in range(5):
            if pos >= end:
                raise Truncated()
            b = data[pos]
            pos += 1
            result |= (b & 0x7F) << shift
            if b < 0x80:
                self.pos = pos
                return result & 0xFFFFFFFF
            shift += 7
        self.pos = pos
        raise ValueError("variable-byte value longer than 5 bytes")

    def signed_vb(self):
        u = self.unsigned_vb()
        return (u >> 1) ^ -(u & 1)  # zigzag


def _sext(value, bits):
    sign = 1 << (bits - 1)
    value &= (1 << bits) - 1
    return value - (sign << 1) if value & sign else value


def read_tag2_3s32(s):
    lead = s.byte()
    sel = lead >> 6
    if sel == 0:
        return [_sext(lead >> 4, 2), _sext(lead >> 2, 2), _sext(lead, 2)]
    if sel == 1:
        b = s.byte()
        return [_sext(lead, 4), _sext(b >> 4, 4), _sext(b, 4)]
    if sel == 2:
        b1 = s.byte()
        b2 = s.byte()
        return [_sext(lead, 6), _sext(b1, 6), _sext(b2, 6)]
    values = []
    sel2 = lead
    for _ in range(3):
        n = (sel2 & 3) + 1
        v = 0
        for k in range(n):
            v |= s.byte() << (8 * k)
        values.append(_sext(v, 8 * n))
        sel2 >>= 2
    return values


def read_tag2_3svariable(s):
    lead = s.byte()
    sel = lead >> 6
    if sel == 0:
        return [_sext(lead >> 4, 2), _sext(lead >> 2, 2), _sext(lead, 2)]
    if sel == 1:  # 5/5/4
        b = s.byte()
        return [_sext(lead >> 1, 5), _sext(((lead & 1) << 4) | (b >> 4), 5), _sext(b, 4)]
    if sel == 2:  # 8/7/7
        b1 = s.byte()
        b2 = s.byte()
        return [_sext(((lead & 0x3F) << 2) | (b1 >> 6), 8),
                _sext(((b1 & 0x3F) << 1) | (b2 >> 7), 7),
                _sext(b2, 7)]
    values = []
    sel2 = lead
    for _ in range(3):
        n = (sel2 & 3) + 1
        v = 0
        for k in range(n):
            v |= s.byte() << (8 * k)
        values.append(_sext(v, 8 * n))
        sel2 >>= 2
    return values


def read_tag8_4s16(s):
    """Data version 2 layout (nibble-packed, high nibble first)."""
    sel = s.byte()
    values = [0, 0, 0, 0]
    nibble = 0
    buf = 0
    for i in range(4):
        kind = sel & 3
        sel >>= 2
        if kind == 0:
            continue
        if kind == 1:
            if nibble == 0:
                buf = s.byte()
                values[i] = _sext(buf >> 4, 4)
                nibble = 1
            else:
                values[i] = _sext(buf, 4)
                nibble = 0
        elif kind == 2:
            if nibble == 0:
                values[i] = _sext(s.byte(), 8)
            else:
                hi = (buf & 0x0F) << 4
                buf = s.byte()
                values[i] = _sext(hi | (buf >> 4), 8)
        else:
            if nibble == 0:
                b1 = s.byte()
                b2 = s.byte()
                values[i] = _sext((b1 << 8) | b2, 16)
            else:
                b1 = s.byte()
                b2 = s.byte()
                values[i] = _sext(((buf & 0x0F) << 12) | (b1 << 4) | (b2 >> 4), 16)
                buf = b2
    return values


def read_tag8_8svb(s, count):
    if count == 1:
        return [s.signed_vb()]
    header = s.byte()
    values = []
    for _ in range(count):
        values.append(s.signed_vb() if header & 1 else 0)
        header >>= 1
    return values


class FrameDef:
    """One frame type's fields, as declared in the header."""

    def __init__(self, names):
        self.names = names
        self.n = len(names)
        self.signed = [0] * self.n
        self.predictor = [0] * self.n
        self.encoding = [0] * self.n
        self.groups = None

    def compile(self):
        """Group fields into (encoding, first index, count) reads: the grouped
        encodings cover several consecutive fields at once."""
        groups = []
        i = 0
        n = self.n
        enc = self.encoding
        while i < n:
            e = enc[i]
            if e == ENC_TAG8_8SVB:
                j = i + 1
                while j < n and j < i + 8 and enc[j] == ENC_TAG8_8SVB:
                    j += 1
                groups.append((e, i, j - i))
                i = j
            elif e in (ENC_TAG2_3S32, ENC_TAG2_3SVARIABLE):
                groups.append((e, i, 3))
                i += 3
            elif e == ENC_TAG8_4S16:
                groups.append((e, i, 4))
                i += 4
            else:
                groups.append((e, i, 1))
                i += 1
        self.groups = groups

    def read_raw(self, s):
        values = [0] * self.n
        for e, i, count in self.groups:
            if e == ENC_SIGNED_VB:
                values[i] = s.signed_vb()
            elif e == ENC_UNSIGNED_VB:
                values[i] = s.unsigned_vb()
            elif e == ENC_NULL:
                pass
            elif e == ENC_TAG8_4S16:
                values[i:i + 4] = read_tag8_4s16(s)
            elif e == ENC_TAG2_3S32:
                values[i:i + 3] = read_tag2_3s32(s)
            elif e == ENC_TAG8_8SVB:
                values[i:i + count] = read_tag8_8svb(s, count)
            elif e == ENC_NEG_14BIT:
                values[i] = -_sext(s.unsigned_vb(), 14)
            elif e == ENC_TAG2_3SVARIABLE:
                values[i:i + 3] = read_tag2_3svariable(s)
            else:
                raise ValueError(f"unknown field encoding {e}")
        # Grouped encodings can overrun the field count at the end of a frame
        # definition; the extra values are padding.
        del values[self.n:]
        return values


class Log:
    """One decoded log. Main-frame fields are numpy arrays indexed by name."""

    def __init__(self, headers, fields, main, slow_fields, slow_time_us, slow, events, stats,
                 gps_fields=(), gps_time_us=None, gps=None):
        self.headers = headers              # {name: value string}
        self.fields = fields                # main field names, in log order
        self.main = main                    # {name: int64 array}, one entry per main frame
        self.slow_fields = slow_fields
        self.slow_time_us = slow_time_us    # int64 array: main-frame time each S frame was logged at
        self.slow = slow                    # {name: int64 array}, one entry per S frame
        self.events = events                # [(time_us, type, dict)]
        self.stats = stats                  # {"frames", "corrupt", "skipped_bytes", "complete", "gps_frames"}
        # G frames: GPS_numSat, GPS_coord[0/1] (deg * 1e7, home already added),
        # GPS_altitude (dm), GPS_speed (cm/s), GPS_ground_course (deg * 10).
        self.gps_fields = list(gps_fields)
        self.gps_time_us = np.zeros(0, dtype=np.int64) if gps_time_us is None else gps_time_us
        self.gps = {} if gps is None else gps

    def __getitem__(self, name):
        return self.main[name]

    def __contains__(self, name):
        return name in self.main

    @property
    def time_us(self):
        return self.main["time"]

    @property
    def time_s(self):
        t = self.main["time"]
        return (t - t[0]) * 1e-6 if len(t) else t.astype(float)

    @property
    def duration_s(self):
        t = self.main["time"]
        return float(t[-1] - t[0]) * 1e-6 if len(t) > 1 else 0.0

    @property
    def sample_rate_hz(self):
        t = self.main["time"]
        if len(t) < 2:
            return 0.0
        return 1e6 / float(np.median(np.diff(t)))

    def header_ints(self, name, default=None):
        value = self.headers.get(name)
        if value is None:
            return default
        try:
            return [int(v, 0) for v in value.split(",")]
        except ValueError:
            return default

    def slow_at(self, name, time_us):
        """The slow field's value in effect at each of time_us (the latest S
        frame at or before it; the first one before any was logged)."""
        values = self.slow.get(name)
        if values is None or len(values) == 0:
            return np.zeros(len(time_us), dtype=np.int64)
        idx = np.searchsorted(self.slow_time_us, time_us, side="right") - 1
        return values[np.clip(idx, 0, len(values) - 1)]

    @property
    def has_gps(self):
        return len(self.gps_time_us) > 0

    def gps_at(self, name, time_us):
        """The GPS field's latest logged value at each of time_us, as slow_at.
        G frames are only written when the fix changes, so this holds the
        last one. Zeros when the log has no GPS."""
        values = self.gps.get(name)
        if values is None or len(values) == 0:
            return np.zeros(len(time_us), dtype=np.int64)
        idx = np.searchsorted(self.gps_time_us, time_us, side="right") - 1
        return values[np.clip(idx, 0, len(values) - 1)]


def parse_headers(data, start):
    """Header lines from `start`; returns (headers, offset of the first frame)."""
    headers = {}
    pos = start
    n = len(data)
    while pos < n and data[pos:pos + 2] == b"H ":
        eol = data.find(b"\n", pos)
        if eol < 0:
            eol = n
        line = data[pos + 2:eol].decode("latin-1")
        name, _, value = line.partition(":")
        headers[name] = value
        pos = eol + 1
    return headers, pos


def _frame_def(headers, kind):
    names = headers.get(f"Field {kind} name")
    if not names:
        return None
    fd = FrameDef(names.split(","))
    for attr, key in (("signed", "signed"), ("predictor", "predictor"), ("encoding", "encoding")):
        value = headers.get(f"Field {kind} {key}")
        if value:
            parsed = [int(v) for v in value.split(",")]
            getattr(fd, attr)[:len(parsed)] = parsed[:fd.n]
    return fd


def _pframe_def(headers, idef):
    """P frames reuse the I frame's names and signedness with their own
    predictors and encodings."""
    fd = FrameDef(idef.names)
    fd.signed = list(idef.signed)
    for attr, key in (("predictor", "predictor"), ("encoding", "encoding")):
        value = headers.get(f"Field P {key}")
        if value:
            parsed = [int(v) for v in value.split(",")]
            getattr(fd, attr)[:len(parsed)] = parsed[:fd.n]
    return fd


def _p_interval(headers):
    """Iterations between logged main frames: 'P interval' is either a plain
    denominator (current firmware) or 'num/denom' (older)."""
    value = headers.get("P interval", "1")
    if "/" in value:
        num, denom = (int(v) for v in value.split("/"))
        return max(1, denom // max(1, num))
    return max(1, int(value))


def _to_int32(v, signed):
    v &= 0xFFFFFFFF
    if signed and v & 0x80000000:
        v -= 1 << 32
    return v


def decode(data, start, end):
    """Decode one log occupying data[start:end]."""
    headers, pos = parse_headers(data, start)
    idef = _frame_def(headers, "I")
    if idef is None:
        raise ValueError("log has no 'Field I name' header")
    pdef = _pframe_def(headers, idef)
    sdef = _frame_def(headers, "S")
    gdef = _frame_def(headers, "G")
    hdef = _frame_def(headers, "H")
    for fd in (idef, pdef, sdef, gdef, hdef):
        if fd is not None:
            fd.compile()

    p_interval = _p_interval(headers)
    minthrottle = int(headers.get("minthrottle", "0") or 0)
    minmotor = int((headers.get("motorOutput", "0") or "0").split(",")[0])
    vbatref = int(headers.get("vbatref", "0") or 0)
    n_main = idef.n
    time_index = idef.names.index("time") if "time" in idef.names else 1
    motor0_index = idef.names.index("motor[0]") if "motor[0]" in idef.names else None
    gps_time_index = gdef.names.index("time") if gdef is not None and "time" in gdef.names else None

    rows = []
    slow_rows = []
    slow_times = []
    gps_rows = []
    gps_times = []
    events = []
    prev = None          # last valid main frame
    prev2 = None         # the one before it
    last_time = 0
    home = [0, 0]
    corrupt = 0          # places where the stream stopped making sense
    skipped = 0          # bytes thrown away getting back in sync
    resyncing = False
    complete = False

    # flashfs pads a log with erased flash up to the next log's sector; a log
    # never ends in 0xFF, so that tail is not data.
    while end > pos and data[end - 1] == 0xFF:
        end -= 1
    s = Stream(data, pos, end)

    def lost_sync(frame_start):
        nonlocal corrupt, skipped, resyncing, prev, prev2
        if not resyncing:
            corrupt += 1
            resyncing = True
        skipped += 1
        s.pos = frame_start + 1
        # P frames are deltas: nothing decodes again until the next I frame.
        prev = prev2 = None

    def apply_main(raw, fd, is_p):
        out = [0] * n_main
        for i in range(n_main):
            v = raw[i]
            p = fd.predictor[i]
            if p == PREDICT_0:
                pass
            elif p == PREDICT_PREVIOUS:
                v += prev[i]
            elif p == PREDICT_STRAIGHT_LINE:
                v += 2 * prev[i] - prev2[i]
            elif p == PREDICT_AVERAGE_2:
                v += int((prev[i] + prev2[i]) / 2)
            elif p == PREDICT_INC:
                v = prev[i] + p_interval
            elif p == PREDICT_1500:
                v += 1500
            elif p == PREDICT_VBATREF:
                v += vbatref
            elif p == PREDICT_MINTHROTTLE:
                v += minthrottle
            elif p == PREDICT_MINMOTOR:
                v += minmotor
            elif p == PREDICT_MOTOR_0:
                v += out[motor0_index]
            else:
                raise ValueError(f"unsupported main-frame predictor {p}")
            out[i] = _to_int32(v, fd.signed[i])
        return out

    def apply_simple(raw, fd, previous=None):
        out = [0] * fd.n
        for i in range(fd.n):
            v = raw[i]
            p = fd.predictor[i]
            if p == PREDICT_HOME_COORD:
                v += home[fd.names[i].endswith("[1]")]
            elif p == PREDICT_LAST_MAIN_FRAME_TIME:
                v += last_time
            elif p == PREDICT_MINTHROTTLE:
                v += minthrottle
            elif p == PREDICT_PREVIOUS and previous is not None:
                v += previous[i]
            out[i] = _to_int32(v, fd.signed[i] or fd.names[i] in GPS_SIGNED_AS_UNSIGNED)
        return out

    while s.pos < end:
        frame_start = s.pos
        kind = data[frame_start]
        s.pos += 1
        try:
            if kind == 0x49:  # 'I'
                raw = idef.read_raw(s)
                # I frames predict only from constants; prev is unused.
                values = apply_main(raw, idef, False)
                valid = True
            elif kind == 0x50:  # 'P'
                raw = pdef.read_raw(s)
                valid = prev is not None
                values = apply_main(raw, pdef, True) if valid else None
            elif kind == 0x53 and sdef is not None:  # 'S'
                values = apply_simple(sdef.read_raw(s), sdef)
                valid = True
            elif kind == 0x47 and gdef is not None:  # 'G'
                values = apply_simple(gdef.read_raw(s), gdef, gps_rows[-1] if gps_rows else None)
                valid = True
            elif kind == 0x48 and hdef is not None:  # 'H'
                home = (apply_simple(hdef.read_raw(s), hdef) + [0, 0])[:2]
                valid = True
            elif kind == 0x45:  # 'E'
                event = _read_event(s)
                valid = True
            else:
                lost_sync(frame_start)
                continue
        except Truncated:
            break
        except ValueError:
            lost_sync(frame_start)
            continue

        # A frame is only trusted if the next byte starts another frame (or
        # the data ends there): otherwise we were decoding garbage.
        if s.pos < end and data[s.pos] not in FRAME_TYPES:
            lost_sync(frame_start)
            continue
        if resyncing and kind == 0x50 and not valid:
            continue  # still waiting for an I frame
        resyncing = False

        if kind == 0x49:
            rows.append(values)
            prev = prev2 = values
            last_time = values[time_index]
        elif kind == 0x50:
            if valid:
                rows.append(values)
                prev2, prev = prev, values
                last_time = values[time_index]
        elif kind == 0x53:
            slow_rows.append(values)
            slow_times.append(last_time)
        elif kind == 0x47:
            gps_rows.append(values)
            # Without a time field (logging every loop) the G frame belongs to
            # the main frame just before it.
            gps_times.append(values[gps_time_index] if gps_time_index is not None else last_time)
        elif kind == 0x45:
            etype, payload = event
            events.append((last_time, etype, payload))
            if etype == EVENT_LOG_END:
                complete = True
                break

    main = {}
    arr = np.array(rows, dtype=np.int64) if rows else np.zeros((0, n_main), dtype=np.int64)
    for i, name in enumerate(idef.names):
        main[name] = arr[:, i]
    slow = {}
    slow_fields = sdef.names if sdef is not None else []
    sarr = np.array(slow_rows, dtype=np.int64) if slow_rows else np.zeros((0, len(slow_fields)), dtype=np.int64)
    for i, name in enumerate(slow_fields):
        slow[name] = sarr[:, i]
    gps = {}
    gps_fields = [n for n in gdef.names if n != "time"] if gdef is not None else []
    for name in gps_fields:
        i = gdef.names.index(name)
        gps[name] = np.array([row[i] for row in gps_rows], dtype=np.int64)
    stats = {"frames": len(rows), "corrupt": corrupt, "skipped_bytes": skipped, "complete": complete,
             "gps_frames": len(gps_rows)}
    return Log(headers, list(idef.names), main, list(slow_fields),
               np.array(slow_times, dtype=np.int64), slow, events, stats,
               gps_fields, np.array(gps_times, dtype=np.int64), gps)


def _read_event(s):
    etype = s.byte()
    if etype == EVENT_SYNC_BEEP:
        return etype, {"time": s.unsigned_vb()}
    if etype == EVENT_FLIGHTMODE:
        return etype, {"flags": s.unsigned_vb(), "lastFlags": s.unsigned_vb()}
    if etype == EVENT_AIRBORNE_STATE:
        return etype, {"state": s.unsigned_vb()}
    if etype == EVENT_DISARM:
        return etype, {"reason": s.unsigned_vb()}
    if etype == EVENT_INFLIGHT_ADJUSTMENT:
        func = s.byte()
        if func & 0x80:
            raw = bytes(s.byte() for _ in range(4))
            return etype, {"function": func & 0x7F, "value": struct.unpack("<f", raw)[0]}
        return etype, {"function": func, "value": s.signed_vb()}
    if etype in (EVENT_CUSTOM_DATA, EVENT_CUSTOM_STRING):
        n = s.byte()
        raw = bytes(s.byte() for _ in range(n))
        return etype, {"data": raw}
    if etype == EVENT_LOGGING_RESUME:
        return etype, {"iteration": s.unsigned_vb(), "time": s.unsigned_vb()}
    if etype == EVENT_LOG_END:
        text = bytes(s.byte() for _ in range(len(LOG_END_TEXT)))
        if text != LOG_END_TEXT:
            raise ValueError("bad end-of-log event")
        return etype, {}
    raise ValueError(f"unknown event type {etype}")


def find_logs(data):
    """(start, end) of every log in a file, in file order. Anything before the
    first header (a rolling-erase fragment) is skipped."""
    starts = []
    i = data.find(LOG_START)
    while i >= 0:
        starts.append(i)
        i = data.find(LOG_START, i + 1)
    return list(zip(starts, starts[1:] + [len(data)]))


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE_DIR = os.path.join(REPO_ROOT, "work", "cache", "blackbox")


def _cache_path(path, index):
    return os.path.join(CACHE_DIR, f"{os.path.basename(path)}.log{index:02d}.npz")


def _save_cache(path, index, log, source_stat):
    arrays = {f"main:{k}": v for k, v in log.main.items()}
    arrays.update({f"slow:{k}": v for k, v in log.slow.items()})
    arrays.update({f"gps:{k}": v for k, v in log.gps.items()})
    arrays["slow_time_us"] = log.slow_time_us
    arrays["gps_time_us"] = log.gps_time_us
    meta = {
        "version": CACHE_VERSION,
        "source_size": source_stat.st_size,
        "source_mtime": int(source_stat.st_mtime),
        "headers": log.headers,
        "fields": log.fields,
        "slow_fields": log.slow_fields,
        "gps_fields": log.gps_fields,
        "events": [(int(t), int(e), {k: (v.hex() if isinstance(v, bytes) else v) for k, v in p.items()})
                   for t, e, p in log.events],
        "stats": log.stats,
    }
    import json
    arrays["meta"] = np.frombuffer(json.dumps(meta).encode(), dtype=np.uint8)
    try:
        os.makedirs(CACHE_DIR, exist_ok=True)
        np.savez_compressed(_cache_path(path, index), **arrays)
    except OSError:
        pass  # read-only location: decoding still worked


def _load_cache(path, index, source_stat):
    import json
    cache = _cache_path(path, index)
    if not os.path.isfile(cache):
        return None
    try:
        with np.load(cache) as z:
            meta = json.loads(bytes(z["meta"]).decode())
            if (meta.get("version") != CACHE_VERSION or meta.get("source_size") != source_stat.st_size
                    or meta.get("source_mtime") != int(source_stat.st_mtime)):
                return None
            main = {k[5:]: z[k] for k in z.files if k.startswith("main:")}
            slow = {k[5:]: z[k] for k in z.files if k.startswith("slow:")}
            gps = {k[4:]: z[k] for k in z.files if k.startswith("gps:")}
            slow_time_us = z["slow_time_us"]
            gps_time_us = z["gps_time_us"]
    except (OSError, ValueError, KeyError):
        return None
    events = [(t, e, p) for t, e, p in meta["events"]]
    return Log(meta["headers"], meta["fields"], main, meta["slow_fields"], slow_time_us, slow, events, meta["stats"],
               meta["gps_fields"], gps_time_us, gps)


def list_logs(path):
    """[(index, start, end, headers)] for every log in the file."""
    with open(path, "rb") as f:
        data = f.read()
    out = []
    for n, (start, end) in enumerate(find_logs(data), 1):
        headers, _ = parse_headers(data, start)
        out.append((n, start, end, headers))
    return out


def read_log(path, index=1, use_cache=True):
    """Decode log number `index` (1-based) from a .bbl file."""
    stat = os.stat(path)
    if use_cache:
        cached = _load_cache(path, index, stat)
        if cached is not None:
            return cached
    with open(path, "rb") as f:
        data = f.read()
    logs = find_logs(data)
    if not logs:
        raise ValueError(f"{path}: no blackbox log header found")
    if not 1 <= index <= len(logs):
        raise ValueError(f"{path} holds {len(logs)} log(s); there is no log {index}")
    start, end = logs[index - 1]
    log = decode(data, start, end)
    if use_cache:
        _save_cache(path, index, log, stat)
    return log


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("path", help=".bbl file")
    parser.add_argument("--index", type=int, default=None, help="Decode this log (1-based); default: list them all")
    parser.add_argument("--csv", default=None, help="Write the log's main frames to this CSV")
    parser.add_argument("--no-cache", action="store_true", help="Neither read nor write the .npz cache")
    args = parser.parse_args()

    if args.index is None:
        for n, start, end, headers in list_logs(args.path):
            log = read_log(args.path, n, use_cache=not args.no_cache)
            armed_s = log.duration_s
            print(f"{n:3d}. {headers.get('Log start datetime', '?'):30s} {(end - start) / 1024:9.1f} KiB "
                  f"{armed_s:7.1f} s @ {log.sample_rate_hz:6.0f} Hz  {log.stats['frames']:7d} frames"
                  f"{'  GPS ' + str(log.stats['gps_frames']) + ' fixes' if log.has_gps else ''}"
                  f"{'' if log.stats['complete'] else '  (no end marker)'}"
                  f"{'  ' + str(log.stats['corrupt']) + ' corrupt spot(s)' if log.stats['corrupt'] else ''}")
        return 0

    log = read_log(args.path, args.index, use_cache=not args.no_cache)
    print(f"log {args.index}: {log.stats['frames']} frames, {log.duration_s:.1f} s @ {log.sample_rate_hz:.0f} Hz, "
          f"{log.stats['corrupt']} corrupt spot(s) ({log.stats.get('skipped_bytes', 0)} bytes skipped), "
          f"{'complete' if log.stats['complete'] else 'no end marker'}")
    print("fields:", ", ".join(log.fields))
    if log.gps_fields:
        print(f"GPS: {log.stats['gps_frames']} frames, fields: {', '.join(log.gps_fields)}")
    elif "Field G name" not in log.headers:
        print("GPS: not in this log (no G frames defined: blackbox_log_gps off, or no GPS feature)")
    if args.csv:
        cols = [log.main[name] for name in log.fields]
        np.savetxt(args.csv, np.column_stack(cols), fmt="%d", delimiter=",", header=",".join(log.fields), comments="")
        print(f"wrote {args.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
