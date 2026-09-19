#!/usr/bin/env python
"""Push a Wingflight CLI preset into a running SITL over its MSP TCP port.

Wingflight's MSP ports double as CLI ports: send a bare '#' on one, keep quiet
for 100 ms, and mspProcessPendingRequest() hands the port to the CLI
(src/main/msp/msp_serial.c). After that it is plain lines of text with a
"# " prompt between them. That is exactly what the Configurator does, so this
needs no firmware support of its own.

Two things to know about the result:
  - A preset ending in `save` reboots the FC, and SITL exits rather than
    restarting itself. Relaunch it. sitl/launch.ps1 -Preset does that cycle.
  - The CLI is refused while the FC is armed (tasks.c passes
    MSP_SKIP_NON_MSP_DATA when ARMED), so apply presets before arming.

Usage:
    work/venv/Scripts/python.exe sitl/apply_preset.py models/presets/edf_jet_tvc.txt
    work/venv/Scripts/python.exe sitl/apply_preset.py --port 5762 --dry-run <file>
"""
import argparse
import socket
import sys
import time

DEFAULT_PORT = 5763  # UART3, the Configurator's port - free unless it is open
PROMPT = b"# "


def read_preset(path):
    """Strip comments and blank lines; everything else is a command."""
    lines = []
    with open(path, encoding="utf-8") as f:
        for raw in f:
            line = raw.split("#", 1)[0].strip() if not raw.lstrip().startswith("#") else ""
            if line:
                lines.append(line)
    return lines


def drain(sock, seconds):
    """Read whatever arrives within a window. The CLI answers at its own pace
    and some commands (save) answer by closing, so this never insists."""
    out = bytearray()
    deadline = time.monotonic() + seconds
    sock.settimeout(0.05)
    while time.monotonic() < deadline:
        try:
            chunk = sock.recv(4096)
        except socket.timeout:
            continue
        except OSError:
            break
        if not chunk:
            break
        out += chunk
        if out.endswith(PROMPT):
            break
    return bytes(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("preset", help="CLI preset file (e.g. models/presets/edf_jet_tvc.txt)")
    parser.add_argument("--host", default="127.0.0.1", help="SITL host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT,
                        help=f"SITL MSP TCP port to use as the CLI (default: {DEFAULT_PORT} = UART3). "
                             "Each MSP port serves one client at a time, so pick one nothing else holds.")
    parser.add_argument("--timeout", type=float, default=2.0,
                        help="Seconds to wait for each command's reply (default: 2)")
    parser.add_argument("--dry-run", action="store_true",
                        help="Print the commands that would be sent and exit")
    parser.add_argument("--quiet", action="store_true", help="Only print warnings and the summary")
    args = parser.parse_args()

    commands = read_preset(args.preset)
    if not commands:
        sys.exit(f"{args.preset}: no commands found (all comments?)")

    if args.dry_run:
        print(f"[preset] {len(commands)} command(s) from {args.preset}:")
        for c in commands:
            print(f"  {c}")
        return

    try:
        sock = socket.create_connection((args.host, args.port), timeout=5)
    except OSError as exc:
        sys.exit(f"Cannot reach SITL at {args.host}:{args.port} ({exc}).\n"
                 "Is SITL running, and is this port free? Each MSP port serves one client at a "
                 "time, so close the Configurator first if it holds this one.")

    with sock:
        # Enter the CLI: a lone '#', then silence past the firmware's 100 ms
        # guard time. Anything sent inside that window aborts the request.
        sock.sendall(b"#")
        time.sleep(0.3)
        banner = drain(sock, 1.5)
        if b"CLI" not in banner and not banner.endswith(PROMPT):
            sys.exit("SITL did not enter CLI mode. It is most likely armed - the firmware ignores "
                     "non-MSP data while armed. Disarm and try again.\n"
                     f"Got: {banner[:200]!r}")
        if not args.quiet:
            print(f"[preset] CLI open on {args.host}:{args.port}, sending {len(commands)} command(s)")

        failed = []
        for cmd in commands:
            sock.sendall(cmd.encode("ascii") + b"\r\n")
            reply = drain(sock, args.timeout).decode("ascii", "replace")
            # The CLI reports a bad command or value in its reply text rather
            # than by any status code, so this is the only way to notice.
            bad = any(m in reply.lower() for m in
                      ("invalid", "unknown", "not found", "out of range", "parse error"))
            if bad:
                failed.append((cmd, " ".join(reply.split())[:160]))
                print(f"[preset] REJECTED: {cmd}\n           {' '.join(reply.split())[:160]}")
            elif not args.quiet:
                print(f"[preset] {cmd}")
            if cmd.strip() in ("save", "exit"):
                # save reboots; SITL exits instead of coming back.
                break

        if failed:
            print(f"\n[preset] {len(failed)} of {len(commands)} command(s) rejected - "
                  "the config is only partly applied.")
            return 1
        print(f"\n[preset] Applied {args.preset}.")
        if any(c.strip() == "save" for c in commands):
            print("[preset] 'save' reboots the FC and SITL exits rather than restarting - "
                  "launch it again for the new config to be live.")
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
