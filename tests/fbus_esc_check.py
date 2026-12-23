#!/usr/bin/env python3
"""Checks the bridge's emulated FBUS ESC against the master's frame formats,
without SITL: 8-, 16- and 24-channel control frames (drivers/fbus_master.h),
whole, in pieces and after noise.

    work/venv/Scripts/python.exe tests/fbus_esc_check.py

Exit code 0 when everything passes. The end-to-end check against the firmware
is tests/sitl-rc-check.ps1 -Mode esc.
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sitl"))
from jsbsim_bridge import FbusEscSensor as Esc  # noqa: E402

PHY_ID = 0x0A
REPLIES = ((Esc.ESC_POWER, 0x00641388), (Esc.ESC_RPM_CONS, 0x00102345), (Esc.ESC_TEMP, 0x19))
SIZES = {8: (0x0D, 16), 16: (0x18, 27), 24: (0x23, 38)}    # channels: length byte, control frame size


def master_frame(channels, phy_id, prim=Esc.PRIM_DATA):
    length, size = SIZES[channels]
    # 0x18 0xFF and 0x23 0xFF among the channels must not pass for a header
    body = (bytes([0xFF, 0x18, 0xFF, 0x23, 0xFF]) + bytes(range(size)))[:size - 2]
    poll = bytes([Esc.phy_id_byte(phy_id), prim]) + bytes(6)
    return (bytes([length]) + body + bytes([Esc.checksum(body)])
            + bytes([0x08]) + poll + bytes([Esc.checksum(poll)]))


def feed(esc, data, chunk):
    """What the ESC sends back when `data` arrives `chunk` bytes at a time."""
    buf, sent = b"", b""
    for i in range(0, len(data), chunk):
        frames, buf = esc.split_frames(buf + data[i:i + chunk])
        sent += b"".join(esc.reply_to(f) for f in frames)
    return sent


def main():
    failed = 0
    for channels, (_, size) in SIZES.items():
        poll, other, null = (master_frame(channels, PHY_ID), master_frame(channels, 3),
                             master_frame(channels, 0, prim=0x00))
        assert len(poll) == size + Esc.DOWNLINK_LEN
        bad = bytearray(poll)
        bad[5] ^= 0x01
        expected = other + null
        for app_id, value in REPLIES:
            expected += poll + Esc.data_frame(PHY_ID, app_id, value)
        cases = {
            "whole": (other + null + poll * 3, 4096),
            "byte by byte": (other + null + poll * 3, 1),
            "after noise": (b"\x23\x00\x18" + bytes(bad) + other + null + poll * 3, 50),
        }
        for name, (data, chunk) in cases.items():
            esc = Esc("127.0.0.1", 0, PHY_ID)
            esc.frames = REPLIES
            ok = feed(esc, data, chunk) == expected and esc.polls == 3
            failed += not ok
            print(f"{'PASS' if ok else 'FAIL'}  {channels:2d} channels, {name}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
