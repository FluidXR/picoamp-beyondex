#pragma once
// Post-mortem trace for -DBEYONDEX_CRASH_TRACE=ON builds, read back with
// tools/crash_trace.py after the board resets.
//
// A hung or crashed speaker just goes quiet, with nothing for the host to read.
// So hangs and faults are turned into watchdog resets, and the trace lives in
// uninitialized RAM, which survives them.
//
// trace_loc() codes (keep tools/crash_trace.py in step):
//   0x01-0x04 main loop: tud_task, audio_task, led, bootsel
//   0x10-0x15 eq_process: entry, before PBE, after PBE, before/after i2s_enqueue
//   0x20/0x21 tud_sof_cb entry/exit    0x30 vendor request callback
//   0x31-0x35 pbe_set_params setters   0x50/0x51 clock set: after i2s / dsp_init
// trace_event() codes: kind in the top byte
//   0x01 vendor request (bmRequestType << 16 | bRequest << 8 | stage)
//   0x02 pbe_set_params result         0x03 set_interface (itf << 8 | alt)
//   0x04 close_EP (itf << 8 | alt)     0x05 clock SET_CUR sample rate
//   0x06 bus: 1 mount, 2 umount, 3 suspend, 4 resume
//   0x07 audio SET (entity << 16 | selector << 8 | bRequest)
//   0x08 first audio packet after a stream start or PBE write (bits << 16 | bytes)

#include <stdint.h>

#ifndef BEYONDEX_CRASH_TRACE
#define BEYONDEX_CRASH_TRACE 0
#endif

#if BEYONDEX_CRASH_TRACE

#define TRACE_MAGIC 0x54524345u // 'TRCE'
#define TRACE_FAULT_MAGIC 0xDEADFA17u
#define TRACE_PANIC_MAGIC 0x9A41C000u // fault_pc = panic fmt address, fault_lr = first arg
#define TRACE_EVENTS 32

typedef struct __attribute__((packed)) {
  uint32_t code;
  uint32_t time_us;
} trace_event_t;

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint32_t location;    // last trace_loc(): where it hung
  uint32_t fault_magic; // TRACE_FAULT_MAGIC / TRACE_PANIC_MAGIC, else no crash
  uint32_t fault_pc;
  uint32_t fault_lr;
  uint32_t head;        // next slot in events[]
  trace_event_t events[TRACE_EVENTS];
} trace_ram_t;

extern trace_ram_t trace_ram;

static inline void trace_loc(uint32_t loc) { trace_ram.location = loc; }

void trace_event(uint32_t code);

#else
#define trace_loc(loc) ((void)0)
#define trace_event(code) ((void)0)
#endif
