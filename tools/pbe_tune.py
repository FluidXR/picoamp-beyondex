#!/usr/bin/env python3
"""
Live-tune Phantom Bass over USB (vendor request 0x45, see main.c).

  python tools/pbe_tune.py                      # show the current tuning
  python tools/pbe_tune.py --cutoff 120 --gain 3
  python tools/pbe_tune.py -i                   # interactive

Changes are lost on power-off; `p` in interactive mode prints them as
#defines for dsp/eq_default_config.h.
"""

from __future__ import annotations

import argparse
import struct
import sys
from dataclasses import dataclass, replace

import usb.core

VID = 0xCAFE
# 0x4034 is the HID diagnostics build
PIDS = (0x4030, 0x4034)

REQ_PBE_PARAMS = 0x45
PAYLOAD = struct.Struct("<fffB")  # pbe_params_t in dsp/eq.h

GAIN_OFF_DB = -60.0  # PBE_GAIN_OFF_DB in pbe-dsp.h

REJECT_HINT = (
    "firmware rejected it; it needs 20 <= cutoff <= 400 Hz, cutoff < high <= 2000 Hz, "
    "gain <= +24 dB, and a gain low enough for that cutoff and band top "
    "(pbe_params_valid in dsp/eq.h)"
)


@dataclass(frozen=True)
class Params:
    cutoff_hz: float
    high_hz: float
    gain_db: float
    bypass: bool

    def describe(self) -> str:
        gain = "muted" if self.gain_db <= GAIN_OFF_DB else f"{self.gain_db:+.1f} dB"
        state = "BYPASSED" if self.bypass else "active"
        return (f"cutoff {self.cutoff_hz:.0f} Hz | harmonics up to {self.high_hz:.0f} Hz | "
                f"gain {gain} | {state}")

    def defines(self) -> str:
        return (f"#define PBE_SPEAKER_CUTOFF_HZ {self.cutoff_hz:.1f}f\n"
                f"#define PBE_BANDPASS_HIGH_HZ {self.high_hz:.1f}f\n"
                f"#define PBE_GAIN_DB {self.gain_db:.1f}f")


class Device:
    def __init__(self, dev: usb.core.Device, timeout_ms: int = 500) -> None:
        self.dev = dev
        self.timeout_ms = timeout_ms

    def read(self) -> Params:
        data = bytes(self.dev.ctrl_transfer(0xC0, REQ_PBE_PARAMS, 0, 0, PAYLOAD.size,
                                            timeout=self.timeout_ms))
        if len(data) != PAYLOAD.size:
            raise RuntimeError(f"expected {PAYLOAD.size} bytes, got {len(data)}")
        cutoff, high, gain, bypass = PAYLOAD.unpack(data)
        return Params(cutoff, high, gain, bool(bypass))

    def write(self, p: Params) -> None:
        payload = PAYLOAD.pack(p.cutoff_hz, p.high_hz, p.gain_db, int(p.bypass))
        self.dev.ctrl_transfer(0x40, REQ_PBE_PARAMS, 0, 0, payload, timeout=self.timeout_ms)


def find_device() -> usb.core.Device:
    for pid in PIDS:
        dev = usb.core.find(idVendor=VID, idProduct=pid)
        if dev is not None:
            return dev
    raise RuntimeError(f"Beyondex not found (vid=0x{VID:04x}, pid one of "
                       f"{', '.join(f'0x{p:04x}' for p in PIDS)})")


def apply(device: Device, new: Params) -> bool:
    try:
        device.write(new)
    except usb.core.USBError as e:
        if e.errno == 32:  # EPIPE: the firmware stalls a set it rejects
            print(REJECT_HINT, file=sys.stderr)
            return False
        raise
    return True


def adjust(current: float, arg: str, nudge: bool = True) -> float:
    """`120` sets the value, `+5` / `-5` nudge it (if `nudge`)."""
    return current + float(arg) if nudge and arg[0] in "+-" else float(arg)


HELP = """\
  c <hz>|+n|-n   speaker cutoff (crossover + bottom of the harmonics band)
  h <hz>|+n|-n   top of the harmonics band
  g <db>         harmonics gain, e.g. g -6 (-60 or lower mutes)
  m              mute / unmute the harmonics (crossover stays on)
  b              bypass PBE entirely / re-enable it, for A/B
  p              print the current tuning as #defines for eq_default_config.h
  <enter>        re-read and show the current tuning
  q              quit"""


def interactive(device: Device) -> None:
    print(HELP)
    params = device.read()
    unmuted_gain = params.gain_db if params.gain_db > GAIN_OFF_DB else 0.0
    print(params.describe())
    while True:
        try:
            line = input("pbe> ").split()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if not line:
            params = device.read()
            print(params.describe())
            continue

        cmd, args = line[0].lower(), line[1:]
        try:
            if cmd == "q":
                return
            elif cmd == "p":
                print(params.defines())
                continue
            elif cmd in ("c", "h", "g") and len(args) == 1:
                field = {"c": "cutoff_hz", "h": "high_hz", "g": "gain_db"}[cmd]
                # Gain can be negative, so its sign is part of the value
                value = adjust(getattr(params, field), args[0], nudge=cmd != "g")
                new = replace(params, **{field: value})
            elif cmd == "m" and not args:
                if params.gain_db > GAIN_OFF_DB:
                    unmuted_gain = params.gain_db
                    new = replace(params, gain_db=GAIN_OFF_DB)
                else:
                    new = replace(params, gain_db=unmuted_gain)
            elif cmd == "b" and not args:
                new = replace(params, bypass=not params.bypass)
            else:
                print(HELP)
                continue
        except ValueError:
            print(f"not a number: {args[0]}")
            continue

        if apply(device, new):
            if new.gain_db > GAIN_OFF_DB:
                unmuted_gain = new.gain_db
        params = device.read()
        print(params.describe())


def main() -> int:
    ap = argparse.ArgumentParser(description="Live-tune Phantom Bass on a Beyondex (vendor request 0x45).")
    ap.add_argument("--cutoff", type=float, metavar="HZ", help="speaker cutoff")
    ap.add_argument("--high", type=float, metavar="HZ", help="top of the harmonics band")
    ap.add_argument("--gain", type=float, metavar="DB", help="harmonics gain (<= -60 mutes)")
    ap.add_argument("--bypass", action=argparse.BooleanOptionalAction,
                    help="skip PBE entirely (--no-bypass re-enables it)")
    ap.add_argument("-i", "--interactive", action="store_true", help="interactive tuning prompt")
    args = ap.parse_args()

    try:
        device = Device(find_device())
        params = device.read()
    except (RuntimeError, usb.core.USBError, usb.core.NoBackendError) as e:
        print(f"error: {e}", file=sys.stderr)
        if isinstance(e, usb.core.USBError) and e.errno == 32:
            print("the firmware was built without PBE_ENABLE, or predates this request",
                  file=sys.stderr)
        elif isinstance(e, usb.core.USBError) and e.errno == 13:
            print("no permission to open the device; see the udev rule in README", file=sys.stderr)
        return 1

    changes = {k: v for k, v in (("cutoff_hz", args.cutoff), ("high_hz", args.high),
                                 ("gain_db", args.gain), ("bypass", args.bypass)) if v is not None}
    if changes:
        if not apply(device, replace(params, **changes)):
            return 1
        params = device.read()

    if args.interactive:
        try:
            interactive(device)
        except usb.core.USBError as e:
            print(f"error: {e}", file=sys.stderr)
            return 1
    else:
        print(params.describe())
    return 0


if __name__ == "__main__":
    sys.exit(main())
