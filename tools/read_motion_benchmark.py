#!/usr/bin/env python3
"""Locate the standalone MCU result and decode an SWD dump. Never accesses hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess

ROOT = Path(__file__).resolve().parent.parent


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--env', choices=('motion_bench_l152', 'motion_bench_l152_48'), required=True)
    ap.add_argument('--elf', type=Path, help='archived ELF matching the dump')
    ap.add_argument('--dump', type=Path, help='OpenOCD dump_image output; omit for dump instructions')
    ap.add_argument('--audit', type=Path, help='12-byte dump starting at motionBenchmarkAuditFailures')
    ap.add_argument('--details', type=Path, help='optional worst-input and diagnostic replay dump')
    ap.add_argument('--out', type=Path)
    args = ap.parse_args()
    elf = args.elf or ROOT/'firmware/.pio/build'/args.env/'firmware.elf'
    nm = Path.home()/'.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm'
    symbols = subprocess.check_output([nm, '-S', elf], text=True)
    match = re.search(r'^([0-9a-f]+) ([0-9a-f]+) [BbDd] motionBenchmark$', symbols, re.M)
    if not match:
        raise SystemExit(f'No motionBenchmark symbol in {elf}')
    address, size = (int(s, 16) for s in match.groups())
    if not args.dump:
        print('After explicitly disabling the physical amplifier, backing up firmware,')
        print('flashing the standalone benchmark, and allowing it to finish, use:')
        target = 'stm32l1'
        print(f'openocd -f interface/stlink.cfg -f target/{target}.cfg -c '
              f'"init; halt; dump_image /tmp/motion-benchmark.bin 0x{address:x} {size}; resume; shutdown"')
        print(f'Then: python tools/read_motion_benchmark.py --env {args.env} '
              '--dump /tmp/motion-benchmark.bin --out .cache/motion-planner/mcu.json')
        return
    data = args.dump.read_bytes()
    if len(data) != size:
        raise SystemExit(f'Wrong dump length: {len(data)}, expected {size}')
    magic, hz, repeats, count, state = struct.unpack_from('<5I', data)
    if magic != 0x4d4f544e or state != 0:
        raise SystemExit(f'Benchmark incomplete: magic={magic:x}, state={state:x}')
    names = re.findall(r'\{"([^"]+)"', (ROOT/'firmware/test/support/MotionBenchCases.h').read_text())
    if len(names) != count or not hz or not repeats or size != 24+32*count:
        raise SystemExit('Result layout or source does not match')
    report = dict(kind='MCU isolated compute; interrupts disabled; no motion validation',
                  environment=args.env, hz=hz, repeats=repeats,
                  elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(), cases=[])
    if args.audit:
        audit_data = args.audit.read_bytes()
        if len(audit_data) != 12:
            raise SystemExit('Wrong audit dump length')
        failures, *digests = struct.unpack('<3I', audit_data)
        if failures:
            raise SystemExit(f'{failures} continuity/finite/jerk audit failures')
        report.update(audit_failures=failures, digests=digests)
    details = args.details.read_bytes() if args.details else None
    if details is not None and len(details) != count*60:
        raise SystemExit('Wrong details dump length')
    for c, name in enumerate(names):
        row = dict(case=name)
        if details is not None:
            d = struct.unpack_from('<15I', details, c*60)
            if d[0] >= repeats or d[1] >= repeats:
                raise SystemExit('Worst sample index outside the bench')
            if d[2] != d[6]+d[7] or not d[4] <= d[3] <= d[2] or d[5] > 1:
                raise SystemExit('Invalid solver diagnostic counts')
            row['worst_samples'] = dict(baseline=d[0], candidate=d[1])
            row['diagnostics'] = dict(zip(('iterations', 'fallbacks', 'forced_midpoints',
                                           'stagnations', 'triangular', 'capped'), d[2:8]))
            row['diagnostic_cycles'] = dict(zip(('append', 'change_velocity', 'rest', 'search',
                                                 'copy', 'extrema', 'integrate'), d[8:15]))
        for k, solver in enumerate(('baseline', 'candidate')):
            low, high, total, failures = struct.unpack_from('<4I', data, 20+c*32+k*16)
            if failures:
                raise SystemExit(f'{name}/{solver}: {failures} rejected plans')
            row[solver] = dict(min_cycles=low, max_cycles=high, mean_cycles=total/repeats,
                               max_us=high/hz*1e6)
        row['max_cycle_speedup'] = row['baseline']['max_cycles']/row['candidate']['max_cycles']
        report['cases'].append(row)
        print(f"{name:26s} {row['baseline']['max_us']:10.2f} -> "
              f"{row['candidate']['max_us']:10.2f} us max  {row['max_cycle_speedup']:6.2f}x")
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2)+'\n')


if __name__ == '__main__':
    main()
