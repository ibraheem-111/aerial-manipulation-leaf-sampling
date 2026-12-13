#!/usr/bin/env python3
"""Read a SiK telemetry radio's settings and link stats over its own USB port. Read-only by default.

    python hardware/scripts/sik_radio.py /dev/ttyUSB0            # ATI, ATI5 (all settings), ATI7 (link)
    python hardware/scripts/sik_radio.py /dev/ttyUSB0 --remote   # also RTI / RTI5: the paired radio, over the air
    python hardware/scripts/sik_radio.py /dev/ttyUSB0 --set S6=0 # change a setting, save (AT&W), reboot (ATZ)

Close QGroundControl, screen and MicroXRCEAgent first: only one program can hold the port.
Find the port with `ls -l /dev/serial/by-id/`. The radio's SERIAL_SPEED must match --baud (default 57600).
"""
import argparse
import re
import sys
import time

import serial


def cmd(s, line, wait=0.7):
    s.write(line.encode() + b"\r\n")
    time.sleep(wait)
    return s.read(2000).decode(errors="replace").strip()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port")
    p.add_argument("--baud", type=int, default=57600)
    p.add_argument("--remote", action="store_true", help="also query the paired radio (RT commands)")
    p.add_argument("--set", action="append", default=[], metavar="Sn=V",
                   help="set register n to V on the local radio, then save and reboot; repeatable")
    a = p.parse_args()
    for kv in a.set:
        if not re.fullmatch(r"S\d{1,2}=\d+", kv):
            sys.exit(f"--set expects Sn=V, e.g. S6=0, got {kv!r}")

    with serial.Serial(a.port, a.baud, timeout=0.3) as s:
        s.reset_input_buffer()
        time.sleep(1.2)                      # guard time: 1 s of silence before +++
        s.write(b"+++")
        time.sleep(1.5)                      # and after
        r = s.read(200)
        if b"OK" not in r:
            r += s.read(200)
            if b"OK" not in cmd(s, "AT") and b"OK" not in r:
                sys.exit(f"no OK from {a.port}: wrong port, wrong --baud, or the port is held by another program")
        try:
            for c in ["ATI", "ATI5", "ATI7"] + (["RTI", "RTI5"] if a.remote else []):
                print(f"--- {c}\n{cmd(s, c, 1.5 if c.startswith('RT') else 0.7) or '(no answer)'}")
            if a.set:
                for kv in a.set:
                    print(f"--- AT{kv}: {cmd(s, 'AT' + kv)}")
                print(f"--- AT&W: {cmd(s, 'AT&W')}")
                cmd(s, "ATZ")                # reboot leaves command mode
                print("--- ATZ: rebooted")
                return
        finally:
            if not a.set:
                cmd(s, "ATO")                # back to data mode, so the link resumes


if __name__ == "__main__":
    main()
