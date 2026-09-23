#!/usr/bin/env python
"""Copy blackbox logs out of SITL's onboard flash into .bbl files.

SITL's dataflash is a file, work/run/blackbox_flash.bin: the chip image from
address 0 up to the highest byte ever written, where everything past the end
counts as erased (0xFF). Logs sit back to back from address 0, each starting
with the blackbox header line below, exactly as on a real FC's flash chip, so
this does what the Configurator's "Save flash to file" does, without a
Configurator - and it works while SITL is still running.

By default every log becomes its own .bbl, named after the log's start time
(SITL stamps logs with the host clock). --combined writes one file holding
all of them, which is what the Configurator saves; Blackbox Explorer reads
either.

The flash is left as it is. Erase it from the Configurator's Blackbox tab,
with the CLI's `flash_erase`, or by deleting the file while SITL is stopped.

Usage:
    work/venv/Scripts/python.exe sitl/extract_blackbox.py
    work/venv/Scripts/python.exe sitl/extract_blackbox.py --list
    work/venv/Scripts/python.exe sitl/extract_blackbox.py --combined --out C:/logs
"""
import argparse
import datetime
import os
import re
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_FLASH = os.path.join(REPO_ROOT, "work", "run", "blackbox_flash.bin")
DEFAULT_OUT = os.path.join(REPO_ROOT, "work", "logs", "blackbox")

LOG_START = b"H Product:Blackbox flight data recorder by Nicholas Sherlock"
LOG_DATETIME = re.compile(rb"H Log start datetime:(\d{4})-(\d\d)-(\d\d)T(\d\d):(\d\d):(\d\d)")
LOG_END = b"End of log\x00"


def used_part(image):
    """The chip image without its erased tail. A log never ends in 0xFF - its
    last bytes are the end-of-log marker - so the trailing run is free space."""
    return image.rstrip(b"\xff")


# SITL's chip: FLASH_FILE_SECTORS (2048) x 64 KiB in drivers/flash_file.c.
DEFAULT_CHIP_SIZE = 128 * 1024 * 1024
ERASED_RUN = re.compile(rb"\xff{256,}")


def in_write_order(image, chip_size):
    """The used data, oldest first. Until the flash fills up, the file ends
    where the newest data does and needs no reordering. Once it has grown to
    the full chip, rolling erase has wrapped it: the newest data runs up to the
    erased free space, and the oldest starts right after it - flashfs finds
    its head and tail the same way. Only then does the longest erased run mean
    anything; before that, the gap between two logs (flashfs starts each log
    on a fresh sector in loop mode) would look just like it."""
    if len(image) < chip_size:
        return used_part(image), False

    runs = [(m.start(), m.end()) for m in ERASED_RUN.finditer(image)]
    if not runs:
        return image, False
    # The free space may straddle the end of the chip: join a run at the end
    # with one at the start.
    if len(runs) > 1 and runs[-1][1] == len(image) and runs[0][0] == 0:
        runs = runs[1:-1] + [(runs[-1][0], runs[0][1] + len(image))]
    start, end = max(runs, key=lambda r: r[1] - r[0])
    doubled = image + image
    return doubled[end % len(image):end % len(image) + len(image) - (end - start)], True


def split_logs(data):
    """(offset, bytes) for each log, in flash order, without the erased
    padding flashfs leaves before the next log's aligned start."""
    starts = []
    i = data.find(LOG_START)
    while i >= 0:
        starts.append(i)
        i = data.find(LOG_START, i + 1)
    return [(s, used_part(data[s:e])) for s, e in zip(starts, starts[1:] + [len(data)])]


def log_name(index, log):
    m = LOG_DATETIME.search(log[:4096])
    if m and m.group(1) != b"0000":
        stamp = "{}{}{}_{}{}{}".format(*(g.decode() for g in m.groups()))
    else:
        stamp = "undated"
    return f"sitl_{stamp}_{index:02d}.bbl"


def describe(log):
    size = f"{len(log) / 1024:8.1f} KiB"
    complete = "complete" if log.endswith(LOG_END) else "no end marker (still logging, or cut short)"
    return f"{size}  {complete}"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--flash", default=DEFAULT_FLASH, help=f"SITL flash image (default: {DEFAULT_FLASH})")
    parser.add_argument("--out", default=DEFAULT_OUT, help=f"Directory for the .bbl files (default: {DEFAULT_OUT})")
    parser.add_argument("--combined", action="store_true", help="Write all logs into one .bbl instead of one per log")
    parser.add_argument("--list", action="store_true", help="Only list the logs on the flash")
    parser.add_argument("--chip-size", type=int, default=DEFAULT_CHIP_SIZE,
                        help=f"Flash size in bytes, to tell a wrapped flash (default: {DEFAULT_CHIP_SIZE}, SITL's)")
    args = parser.parse_args()

    if not os.path.isfile(args.flash):
        sys.exit(f"{args.flash} not found - SITL creates it on start, with a build that has USE_FLASH_FILE.")
    with open(args.flash, "rb") as f:
        data, wrapped = in_write_order(f.read(), args.chip_size)

    logs = split_logs(data)
    if not logs:
        print(f"No complete log on {args.flash} ({len(data)} bytes used).")
        return 0

    print(f"{len(logs)} log(s), {len(data) / 1024:.1f} KiB used on {args.flash}:")
    if wrapped and logs[0][0] > 0:
        print(f"  (the flash has wrapped: the first {logs[0][0] / 1024:.1f} KiB are the end of a log whose "
              "start rolling erase has overwritten - skipped, it has no header to decode it with)")
    for n, (offset, log) in enumerate(logs, 1):
        print(f"  {n:2d}. @{offset:#010x} {describe(log)}  {log_name(n, log)}")
    if args.list:
        return 0

    os.makedirs(args.out, exist_ok=True)
    if args.combined:
        name = datetime.datetime.now().strftime("sitl_flash_%Y%m%d_%H%M%S.bbl")
        path = os.path.join(args.out, name)
        with open(path, "wb") as f:
            f.write(data[logs[0][0]:])
        print(f"Wrote {path}")
    else:
        for n, (_, log) in enumerate(logs, 1):
            path = os.path.join(args.out, log_name(n, log))
            with open(path, "wb") as f:
                f.write(log)
            print(f"Wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
