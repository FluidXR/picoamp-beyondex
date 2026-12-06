#!/usr/bin/env python3
"""
Show what a -DBEYONDEX_CRASH_TRACE=ON build recorded before its last reset.

  python3 tools/crash_trace.py [build-trace/beyondex_usb_speaker.elf]

The ELF must be the one running on the board; it's only used to look up the
panic message.
"""

import struct
import sys
from pathlib import Path

import usb.core

REQ_CRASH_TRACE = 0x46
N_EVENTS = 32
HDR = struct.Struct("<IIIIIII")  # watchdog_reboot + trace_ram_t header (crash_trace.h)
EV = struct.Struct("<II")
SIZE = HDR.size + N_EVENTS * EV.size

TRACE_MAGIC = 0x54524345
FAULT_MAGIC = 0xDEADFA17
PANIC_MAGIC = 0x9A41C000

LOC = {0x01: "main loop: tud_task", 0x02: "main loop: audio_task", 0x03: "main loop: led",
       0x04: "main loop: bootsel", 0x10: "eq_process: entry", 0x11: "eq_process: before PBE",
       0x12: "eq_process: after PBE", 0x14: "eq_process: before i2s_enqueue",
       0x15: "eq_process: after i2s_enqueue", 0x20: "tud_sof_cb: entry", 0x21: "tud_sof_cb: exit",
       0x30: "vendor request callback", 0x31: "pbe_set_params: mute", 0x32: "pbe_set_params: cutoff",
       0x33: "pbe_set_params: band top", 0x34: "pbe_set_params: gain", 0x35: "pbe_set_params: done",
       0x50: "clock set: after i2s_mclk_change_clock", 0x51: "clock set: after dsp_init"}
STAGE = {1: "SETUP", 2: "DATA", 3: "ACK"}  # TinyUSB control_stage_t
BUS = {1: "mount", 2: "umount", 3: "suspend", 4: "resume"}


def describe(code: int) -> str:
    kind, a, b, c = code >> 24, (code >> 16) & 0xFF, (code >> 8) & 0xFF, code & 0xFF
    if kind == 0x01:
        return f"vendor request 0x{b:02x} (bmRequestType 0x{a:02x}) {STAGE.get(c, c)}"
    if kind == 0x02:
        return f"PBE write {'accepted' if c else 'rejected'}"
    if kind == 0x03:
        return f"set_interface {b} alt {c}" + (" (stream start)" if c else " (stream stop)")
    if kind == 0x04:
        return f"close endpoints, interface {b}"
    if kind == 0x05:
        return "clock SET_CUR sample rate"
    if kind == 0x06:
        return BUS.get(c, f"bus event {c}")
    if kind == 0x07:
        return f"audio SET entity {a} selector {b} request {c}"
    if kind == 0x08:
        return f"first audio packet: {code & 0xFFFF} bytes, {a}-bit"
    return f"0x{code:08x}"


def elf_string(elf: Path, addr: int) -> str:
    # Reads the ELF by hand so this works without the ARM binutils
    data = elf.read_bytes()
    shoff, = struct.unpack_from("<I", data, 0x20)
    shentsize, shnum = struct.unpack_from("<HH", data, 0x2E)
    for i in range(shnum):
        _, sh_type, _, sh_addr, sh_offset, sh_size = struct.unpack_from("<IIIIII", data, shoff + i * shentsize)
        if sh_type == 1 and sh_addr <= addr < sh_addr + sh_size:  # SHT_PROGBITS
            start = sh_offset + addr - sh_addr
            return data[start:data.index(b"\0", start)].decode(errors="replace")
    return f"<no string at 0x{addr:08x} in {elf}>"


def main() -> int:
    elf = Path(sys.argv[1] if len(sys.argv) > 1 else
               Path(__file__).resolve().parent.parent / "build-trace" / "beyondex_usb_speaker.elf")
    dev = next((d for pid in (0x4030, 0x4034) if (d := usb.core.find(idVendor=0xCAFE, idProduct=pid))), None)
    if dev is None:
        print("Beyondex not found", file=sys.stderr)
        return 1
    try:
        data = bytes(dev.ctrl_transfer(0xC0, REQ_CRASH_TRACE, 0, 0, SIZE, timeout=1000))
    except usb.core.USBError as e:
        print(f"error: {e} (is the board running a crash-trace build?)", file=sys.stderr)
        return 1

    watchdog, magic, loc, fault_magic, fault_pc, fault_lr, head = HDR.unpack_from(data)
    print("previous run ended in a watchdog reset" if watchdog else "previous run: no watchdog reset")
    if magic != TRACE_MAGIC:
        print("no trace from the previous run (power-on, or first boot of this build)")
        return 0
    if fault_magic == PANIC_MAGIC:
        print(f'PANIC: "{elf_string(elf, fault_pc).strip()}"')
    elif fault_magic == FAULT_MAGIC:
        print(f"HARD FAULT at pc=0x{fault_pc:08x} lr=0x{fault_lr:08x} (addr2line -e {elf})")
    print(f"last location: 0x{loc:02x} {LOC.get(loc, '?')}")

    events = [EV.unpack_from(data, HDR.size + ((head + i) % N_EVENTS) * EV.size) for i in range(N_EVENTS)]
    events = [e for e in events if e != (0, 0)]
    if events:
        print(f"last {len(events)} events (ms, relative to the last one):")
        t_end = events[-1][1]
        for code, t in events:
            print(f"  {(t - t_end) / 1000:10.1f}  {describe(code)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
