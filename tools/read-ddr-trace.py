#!/usr/bin/env python3
"""Decode the emuMMC DDR200 trace from an Atmosphère fatal report.

Hold VOL+ and VOL- for three seconds on the console, then run this on the
report_*.bin it writes to atmosphere/fatal_errors. Reads trace versions 31
(v1.0.1) and 32 (v1.0.2, adds the SD write cache).
"""

import struct
import sys
from pathlib import Path

MAGIC = 0x32454641  # 'AFE2'
TRACE_ID = 0x44445232303000
VERSIONS = (31, 32, 33, 34, 35)
WAKE_FAILURE = 0xDD200066

STAGES = (
    'boot', 'card initialization', 'ready', 'native SD open', 'host state check',
    'read CMD6 status', 'check DDR200 function', 'set DDR200 function', 'set clock',
    'tuning sweep', 'card status check', 'read', 'write', 'restore SDR12 access mode',
    'DMA polling', 'native SD power recovery', 'early SD power recovery', 'verify SD card identity',
    'verify DMA buffers after native open', 'reset DDR200 command system', 'wait for Horizon SD power',
    'native SD close',
)
RATES = ('unavailable', 'SDR104', '166.40 MHz DDR200', 'full-rate DDR200')
SWEEPS = {0: 'initial tuning', 1: 'handoff tuning', 3: 'recovery tuning', 4: 'full-rate upgrade'}
POWER_EVENTS = ('paired native close started', 'SDR104 before native close', 'native SD closed',
                'native SD opened', 'DDR200 reassertion after native close', 'retained DDR200 verified',
                'wake reassertion started', 'waiting for Horizon SD power')
COMMAND_FAILURES = ('unknown', 'clock disabled', 'command inhibit', 'DMA setup',
                    'command response', 'DMA transfer', 'card busy')
DMA_MODES = ('unconfigured DMA', 'SDMA 512 KiB', 'SDMA 256 KiB', 'ADMA2')
DROP_REASONS = ('unspecified', 'no passing eye', 'no verified guarded pair', 'verification buffer unavailable',
                'verification command failed', 'verification data differed', 'verification timed out',
                'clock or tap readback failed', 'writes require two guarded taps', 'diagnostic transition',
                'retained-link wake verification', 'native close for sleep', 'card stopped responding',
                'distinct I/O retries exhausted')
OPERATIONS = ('none', 'read', 'write', 'controller open', 'controller close')
OP_PHASES = ('none', 'entering', 'waiting on SD mutex', 'waiting on NAND mutex',
             'inside operation', 'releasing mutexes')
CACHE_STATUS = ('never probed (no SD write yet)', 'watchdog thread not running',
                'register buffer unavailable', 'card does not advertise CMD48 (SD 6.0 extensions)',
                'CMD48 general information read failed', 'general information header invalid',
                'no performance enhancement extension', 'performance register read failed',
                'card offers no cache', 'enabled', 'enable command failed',
                'enable readback failed', 'card ignored the enable')
STREAM_FLAGS = ((1, 'served'), (2, 'waited'), (4, 'miss'), (8, 'side'), (16, 'restart'),
                (32, 'issued'), (64, 'skip'), (128, 'no-free-half'))

# The history: 48 slots of 16 bytes after the registers. Runtime events
# first, then the last SD reads, then fixed slots (ddr_trace.h DdrDmaSample).
HISTORY = 0x150
STREAM_SLOTS = 22   # 17 from version 35, followed by 5 small-write timing slots
FIXED_SLOTS = 23
RUNTIME_SLOTS = 3
WRITE_TIMING = HISTORY + (RUNTIME_SLOTS + 17) * 16
FIXED = HISTORY + (48 - FIXED_SLOTS) * 16
SLOT_POWER, SLOT_CACHE, SLOT_WRITES, SLOT_MAPPINGS, SLOT_CACHE_STATUS = 0, 1, 2, 3, 4
SLOT_HANDOFF, SLOT_READS, SLOT_HOST = 5, 6, 7
SLOT_STREAM, SLOT_WRITE_PATTERN, SLOT_STATS, SLOT_DROP, SLOT_FAILURES = 8, 12, 13, 14, 15


def u64(data, offset):
    return struct.unpack_from('<Q', data, offset)[0]


def slot(data, index):
    return struct.unpack_from('<QQ', data, FIXED + index * 16)


def rate(blocks, usec):
    return f'{blocks * 512 / usec:.2f} MB/s' if usec else 'n/a'


def eye_text(left, right):
    return f'{left}–{right} ({right - left + 1})' if left <= right else 'unavailable'


def format_drop(source, target, reason, probes, left, right):
    detail = DROP_REASONS[reason] if reason < len(DROP_REASONS) else f'reason {reason}'
    return (f'{RATES[source]} → {RATES[target]}, {detail}, {probes} distinct taps attempted, '
            f'eye {eye_text(left, right)}')


def print_link(gprs):
    state = gprs[30]
    mode = (gprs[28] >> 16) & 7
    print(f'Last sampled UHS mode {mode}' + (' (expected 4)' if mode != 4 else ''))
    ready_khz = gprs[6] & 0xFFFFFFFF
    current = f'{ready_khz / 1000:.2f} MHz DDR200' if (state & 0x103) == 0x103 else RATES[state & 3]
    print(f'Link {current}, ready {bool(state & 0x100)}, full rate unstable {bool(state & 0x200)}, '
          f'upgrade attempts {(state >> 16) & 0xFF}')
    print(f'Last data/scan clock {(gprs[28] >> 32) / 1000:.2f} MHz, HC2/clock {gprs[28] & 0xFFFFFFFF:08X}, '
          f'CAR source {gprs[29] >> 32:08X}, vendor clock {gprs[29] & 0xFFFFFFFF:08X}')
    print(f'CMD6 group 3 supported {(gprs[5] >> 32) & 0xFFFF:#06x}, selected {(gprs[5] >> 16) & 0xFF}, '
          f'group 4 supported {gprs[5] & 0xFFFF:#06x}, selected {(gprs[5] >> 24) & 0xFF}')


def print_errors(data, gprs):
    errors = gprs[6] >> 32
    print(f'Data command failures {errors}, of them CMD25 writes {gprs[30] >> 48}')
    if errors:
        for label, meta, status in (('First', gprs[9], gprs[10]), ('Last', gprs[7], gprs[8])):
            phase = (meta >> 32) & 0xFF
            print(f'  {label}: CMD{(meta >> 16) & 0xFFFF}, '
                  f'{COMMAND_FAILURES[phase] if phase < len(COMMAND_FAILURES) else phase}, '
                  f'tap {(meta >> 40) & 0xFF}, {(status >> 32) / 1000:.2f} MHz, '
                  f'error {(status >> 16) & 0xFFFF:04X}, IRQ {status & 0xFFFF:04X}, '
                  f'Auto CMD12 {meta >> 48:04X}, blocks {meta & 0xFFFF}')
    recoveries, = struct.unpack_from('<I', data, 0x12C)
    print(f'Link recoveries {recoveries & 0xFFFF}/{recoveries >> 16} successful')
    hygiene, verify = gprs[11], gprs[12]
    print(f'CMD12 / CMD13 / CMD-DAT reset passed {(hygiene >> 8) & 0xFFFFFF}/{hygiene >> 32}, '
          f'last flags {hygiene & 7:03b}')
    print(f'Two-tap data checks passed {(verify >> 16) & 0xFFFF}/{verify >> 32}, '
          f'last pair {(verify >> 8) & 0xFF} and {verify & 0xFF}')
    when, drop = slot(data, SLOT_DROP)
    if when:
        print('Latest clock drop ' + format_drop(drop & 3, (drop >> 8) & 3, (drop >> 16) & 0xFF,
              (drop >> 24) & 0xFF, (drop >> 32) & 0xFF, (drop >> 40) & 0xFF))
    failures = errors
    if failures > 8:
        print(f'{failures - 8} earlier failure records exceeded capacity')
    for i in range(max(0, failures - 8), failures):
        irq, blocks, remaining, flags = struct.unpack_from(
            '<IHHQ', data, FIXED + (SLOT_FAILURES + i % 8) * 16)
        mode = (flags >> 36) & 3
        cmd, tap = (flags >> 46) & 0xFF, (flags >> 28) & 0xFF
        adma_error, progress = (flags >> 38) & 0xFF, (flags >> 19) & 0x1FF
        sampled, descriptors = (flags >> 54) & 1, flags >> 55
        if mode == 3:
            report = f'{progress}/{descriptors} descriptors done' if sampled else 'progress unavailable'
            report += f', ADMA error {adma_error:#04x}'
        else:
            report = f'{progress} restarts'
        left = f', {remaining} blocks remaining' if sampled else ''
        print(f'  CMD{cmd}, {DMA_MODES[mode]}, tap {tap}, {blocks} blocks{left}, '
              f'DMA offset {flags & 0x7FFFF:#07x}, {report}, IRQ {irq:#010x}')


def print_rates(data, gprs):
    for i, label in enumerate(('Read', 'Write')):
        for base, name in ((14, 'SD command'), (18, 'SD filesystem')):
            blocks, usec = gprs[base + i * 2:base + i * 2 + 2]
            print(f'{label} {name} {rate(blocks, usec)} across {blocks * 512 / 1048576:.2f} MiB since boot')
    for label, index in (('reads', SLOT_READS), ('writes', SLOT_WRITES)):
        usec, blocks = slot(data, index)
        if usec:
            print(f'ADMA2 {label} {rate(blocks, usec)} across {blocks / 2048:.2f} MiB')
    blocks, usec = gprs[22] & 0xFFFFFFFF, gprs[22] >> 32
    copied, dma_us = gprs[23] & 0xFFFFFFFF, gprs[23] >> 32
    if blocks and usec and dma_us:
        print(f'199.68 MHz reads of at least 256 KiB: {rate(blocks, usec)} across {blocks / 2048:.2f} MiB')
        print(f'  DMA wait {dma_us / usec:.1%} of command time, bounce-buffer data {copied / blocks:.1%}')
    commands, restarts = gprs[2] >> 32, gprs[2] & 0xFFFFFFFF
    if commands:
        print(f'  {commands} commands, average {blocks / (2 * commands):.1f} KiB, '
              f'largest {(gprs[31] & 0xFFFFFFFF) / 2:.1f} KiB, {restarts} SDMA boundary restarts')
    print(f'Largest Horizon read at the SD hook {(gprs[31] >> 32) / 2:.1f} KiB')


def print_write_pattern(data, gprs):
    calls_word, sizes = slot(data, SLOT_WRITE_PATTERN)
    calls, sequential = calls_word & 0xFFFFFFFF, calls_word >> 32
    if not calls:
        return
    small, medium, largest = sizes & 0xFFFFF, (sizes >> 20) & 0xFFFFF, sizes >> 40
    blocks, usec = gprs[20], gprs[21]
    gap_us, gaps = struct.unpack_from('<QQ', data, 0x110)
    print(f'SD filesystem writes: {calls}, average {blocks / (2 * calls):.1f} KiB, largest {largest / 2:.1f} KiB, '
          f'{sequential} continue the previous write')
    print(f'  32 KiB or less {small}, up to 128 KiB {medium}, larger {calls - small - medium}')
    if gaps:
        print(f'  time inside writes {usec / 1e6:.3f}s, between back-to-back writes {gap_us / 1e6:.3f}s '
              f'({gaps} gaps, average {gap_us / gaps:.0f} us)')


def print_small_writes(data):
    calls_cmds, hook_us, lock_us, cal_us, data_us, cmd_us = struct.unpack_from('<6Q', data, WRITE_TIMING)
    hook_hist = struct.unpack_from('<8H', data, WRITE_TIMING + 48)
    data_hist = struct.unpack_from('<8H', data, WRITE_TIMING + 64)
    calls, cmds = calls_cmds & 0xFFFFFFFF, calls_cmds >> 32
    if not calls and not cmds:
        return
    print(f'Small SD writes (4 KiB or less): {calls} FS calls, {cmds} write commands')
    if calls:
        print(f'  per call: {hook_us / calls:.0f} us in the hook, of it {lock_us / calls:.0f} us taking locks')
    if cmds:
        print(f'  per command: {cmd_us / cmds:.0f} us, of it {cal_us / cmds:.0f} us pad calibration, '
              f'{data_us / cmds:.0f} us data phase to transfer complete, '
              f'{(cmd_us - cal_us - data_us) / cmds:.0f} us rest')
    edges = ['<0.5', '<1', '<2', '<4', '<8', '<16', '<32', '>=32']
    print('  ms         ' + ' '.join(f'{e:>6}' for e in edges))
    print('  FS calls   ' + ' '.join(f'{n:>6}' for n in hook_hist))
    print('  data phase ' + ' '.join(f'{n:>6}' for n in data_hist))


def print_stream(data, gprs, version):
    maps, = struct.unpack_from('<I', data, 0x120)
    served, result = struct.unpack_from('<II', data, 0x130)
    print('Read stream')
    print(f'  served {served / 2048:.2f} MiB, fills {(gprs[4] >> 32) & 0xFFFF} completed, '
          f'{gprs[4] >> 48} failed; window map attempts {maps}, last result {result:#010x}')
    stats = struct.unpack_from('<8Q', data, FIXED + SLOT_STREAM * 16)
    restarts, waits, wait_us, unused, full, misses, miss_blocks, side = stats
    print(f'  large non-adjacent restarts {restarts}, small side reads {side}')
    print(f'  waits for an in-flight fill {waits}, total {wait_us / 1000:.1f} ms'
          + (f', average {wait_us / waits:.0f} us' if waits else ''))
    print(f'  misses {misses} ({miss_blocks / 2048:.2f} MiB read directly), '
          f'fill data never served {unused / 2048:.2f} MiB, prefetch skipped (both halves full) {full}')

    count = gprs[3] >> 48
    capacity = (17 if version >= 35 else STREAM_SLOTS) * 2
    print(f'Last SD hook reads ({min(count, capacity)} of {count})')
    start = count % capacity if count >= capacity else 0
    for i in range(min(count, capacity)):
        value = u64(data, HISTORY + RUNTIME_SLOTS * 16 + ((start + i) % capacity) * 8)
        sector, blocks, flags, wait = value >> 32, (value >> 16) & 0xFFFF, (value >> 8) & 0xFF, value & 0xFF
        names = ','.join(name for bit, name in STREAM_FLAGS if flags & bit) or '-'
        print(f'  sector {sector:>10} +{blocks:<5} {names}' + (f', waited {wait * 100} us' if wait else ''))


def print_write_cache(data, version):
    if version == 32:
        flushes, flags = struct.unpack_from('<II', data, 0x110)
        state = 'enabled' if flags & 0x10000 else 'enable failed' if flags & 0x20000 else 'not probed or no cache'
        print(f'SD write cache {state} (v32 trace has no probe detail), {flushes} flushes')
        return
    status, flush_us = slot(data, SLOT_CACHE_STATUS)[0], slot(data, SLOT_CACHE)[1]
    flushes = slot(data, SLOT_CACHE)[0]
    stats = slot(data, SLOT_CACHE_STATUS)[1]
    failures, lost, max_us = stats & 0xFFFF, (stats >> 16) & 0xFFFF, stats >> 32
    code = status & 0xFF
    scr, detail = (status >> 8) & 0xFFF, (status >> 20) & 0xFFFFFFFF
    text = CACHE_STATUS[code] if code < len(CACHE_STATUS) else f'status {code}'
    print(f'SD write cache: {text}')
    if code:
        print(f'  SCR: SD spec {scr & 0xF}, spec3 {(scr >> 4) & 1}, spec4 {(scr >> 5) & 1}, '
              f'CMD_SUPPORT {(scr >> 8) & 0xF:04b} (CMD48 bit 2)')
    if code in (5, 6) and version >= 34:
        print(f'  general information: {detail & 0xFF} extensions, length {(detail >> 8) & 0x3FF}, '
              f'revision {"nonzero" if detail >> 28 & 1 else "0"}, '
              f'{(detail >> 18) & 0x3FF}/512 bytes never written by the card')
    elif code >= 6:
        print(f'  extension registers: {detail & 0xFF} extensions, first SFC {detail >> 16:#06x}, '
              f'performance support byte {(detail >> 8) & 0xFF:#04x}')
    average = f', average {flush_us / flushes / 1000:.2f} ms, longest {max_us / 1000:.2f} ms' if flushes else ''
    print(f'  {flushes} flushes{average}; {failures} failed, {lost} power losses with unflushed data')


def print_lifecycle(data, gprs):
    attempts, passed = slot(data, SLOT_POWER)
    print('SD power lifecycle since boot')
    for event, label in enumerate(POWER_EVENTS):
        count = (attempts >> (8 * event)) & 0xFF
        if count:
            print(f'  {label}: {(passed >> (8 * event)) & 0xFF}/{count} successful')
    for action, entry in zip(('map', 'unmap'), slot(data, SLOT_MAPPINGS)):
        if entry:
            print(f'  Last descriptor {action} DAS {entry >> 32:#010x}, result {entry & 0xFFFFFFFF:#010x}')
    commands, handoff_restarts = slot(data, SLOT_HANDOFF)
    all_restarts, _ = slot(data, SLOT_STATS)
    print(f'  Handoff SDMA commands {commands}, handoff restarts {handoff_restarts}, '
          f'outside handoff {max(0, all_restarts - handoff_restarts)}')
    print(f'  Early card power recoveries {gprs[13] & 0xFFFFFFFF}, waits for Horizon {gprs[13] >> 32}')
    before, after = struct.unpack_from('<II', data, 0x124)
    for label, sample in (('Before handoff', before), ('After native open', after)):
        print(f'  {label} GPIO state {sample & 0xFFFF:04X}, power pinmux {sample >> 16:04X}')
    op, phase, age, depth = gprs[24:28]
    if depth:
        kind = op >> 16
        print(f'Oldest active hook: {OPERATIONS[kind] if kind < len(OPERATIONS) else kind}, '
              f'MMC ID {op & 0xFFFF}, {OP_PHASES[phase] if phase < len(OP_PHASES) else phase}, '
              f'{age / 1e6:.3f}s, nesting {depth}')


def print_events(data, gprs):
    count = gprs[3] & 0xFFFFFFFF
    if not count:
        return
    print(f'Link events (last {min(count, RUNTIME_SLOTS)} of {count})')
    for i in range(max(0, count - RUNTIME_SLOTS), count):
        usec, byte_count, clock, reasserts, kind, left, right, tap, drive = struct.unpack_from(
            '<IIH6B', data, HISTORY + (i % RUNTIME_SLOTS) * 16)
        if kind == 5:
            print(f'  +{usec} us link {RATES[left & 3]}, ready {bool(right)}, '
                  f'unstable {bool(drive & 128)}, upgrade attempts {drive & 127}')
        elif kind == 6:
            event = POWER_EVENTS[left] if left < len(POWER_EVENTS) else str(left)
            print(f'  +{usec} us {event}, {"OK" if right else "failed"}')
        elif kind == 7:
            print(f'  +{usec} us clock drop ' + format_drop(drive >> 6, (drive >> 4) & 3,
                  drive & 15, tap, left, right))
        else:
            applied = 'none' if tap == 255 else str(tap)
            print(f'  +{usec} us {SWEEPS.get(kind, f"sweep {kind}")} at {clock / 100:.2f} MHz, '
                  f'eye {eye_text(left, right)}, applied tap {applied}, '
                  f'{byte_count} bytes since reassert {reasserts}')


def decode(path):
    data = path.read_bytes()
    if len(data) < 0x450:
        raise ValueError(f'{path} is too short for a DDR200 trace')
    magic, reason, title = struct.unpack_from('<IIQ', data)
    gprs = struct.unpack_from('<32Q', data, 0x10)
    version = gprs[0] & 0xFF
    if magic != MAGIC or gprs[0] >> 8 != TRACE_ID:
        raise ValueError(f'{path} does not contain an emuMMC DDR200 trace')
    if version not in VERSIONS:
        raise ValueError(f'{path} has trace version {version}; this decoder reads {VERSIONS}')

    print(f'{path}\nTrace version {version}, FS title {title:016X}, reason {reason:08X}')
    if reason == WAKE_FAILURE:
        print('Automatic sleep/wake failure snapshot')
    stage = gprs[1] >> 32
    print(f'Stage {STAGES[stage] if stage < len(STAGES) else stage}, detail {gprs[1] & 0xFFFFFFFF:#x}')
    if stage == STAGES.index('DMA polling') and ((gprs[1] >> 16) & 0xFFFF) == 6:
        print(f'  CMD6 {"SET" if gprs[1] & 0x8000 else "CHECK"}, groups 3 to 1 function bits '
              f'{gprs[1] & 0x0FFF:03x}')
    print_link(gprs)
    print_errors(data, gprs)
    print_rates(data, gprs)
    if version >= 32:
        print_write_cache(data, version)
    if version >= 34:
        print_write_pattern(data, gprs)
    if version >= 35:
        print_small_writes(data)
    print_stream(data, gprs, version)
    print_lifecycle(data, gprs)
    print_events(data, gprs)


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(f'usage: {sys.argv[0]} report_*.bin')
    for argument in sys.argv[1:]:
        decode(Path(argument))
