#!/usr/bin/env python3
"""Compare repeated SWD/DWT runs and write a hardware benchmark report."""
import argparse
import hashlib
import json
from pathlib import Path
import struct


def load_runs(directory):
    manifest = json.loads((directory/'runs.json').read_text())
    if not manifest['runs']:
        raise ValueError('No completed runs')
    elf_hash = hashlib.sha256((directory/'firmware.elf').read_bytes()).hexdigest()
    if elf_hash != manifest['elf_sha256']:
        raise ValueError('ELF hash mismatch')
    runs = []
    for item in manifest['runs']:
        run = json.loads((directory/item['json']).read_text())
        if run['elf_sha256'] != elf_hash or run['audit_failures']:
            raise ValueError('Wrong ELF or failed audit')
        if not run['digests'] or not run['cases'] or not run['repeats']:
            raise ValueError('Missing benchmark results')
        for row in run['cases']:
            for solver in ('baseline', 'candidate'):
                timing = row[solver]
                if not 0 < timing['min_cycles'] <= timing['mean_cycles'] <= timing['max_cycles']:
                    raise ValueError('Invalid cycle measurements')
        if runs and any(run[k] != runs[0][k] for k in ('digests', 'hz', 'repeats')):
            raise ValueError('Results changed between resets')
        runs.append(run)
    return manifest, runs


def render(baseline, candidate, previous=None):
    bm, base = load_runs(baseline)
    cm, cand = load_runs(candidate)
    if base[0]['hz'] != 32000000 or cand[0]['hz'] != 48000000:
        raise ValueError('Expected a 32 MHz baseline and 48 MHz candidate')
    if base[0]['digests'] != cand[0]['digests']:
        raise ValueError('Planner digests differ across clocks')
    names = [r['case'] for r in base[0]['cases']]
    if any([r['case'] for r in run['cases']] != names for run in base+cand):
        raise ValueError('Case lists differ')
    lines = ['# L152: 32 MHz versus 48 MHz on hardware', '',
             'Measure planner compute time before putting an overclock in the servo.', '',
             '**CPU-only bench result, not motion, USB, or environmental validation.**', '',
             'The detached board uses HSI at nominal 16 MHz, PLL ×6 (96 MHz VCO),',
             'and SYSCLK /3 or /2. At 48 MHz both APB buses use /2 (24 MHz).',
             'Range 1, one flash wait state, prefetch and 64-bit flash access stay enabled.',
             '48 MHz exceeds ST\'s core/AHB/flash rating. No output IO is initialized;',
             'interrupts and SysTick are disabled during compute measurements.', '',
             '| Clock | Complete reset/run passes | Plans checked | Host/DWT clock check (MHz) |',
             '|---|---:|---:|---:|']
    for manifest, runs in ((bm, base), (cm, cand)):
        hz = [r['host_checked_hz']/1e6 for r in manifest['runs']]
        plans = len(runs)*len(names)*runs[0]['repeats']*2
        lines.append(f'| {runs[0]["hz"]/1e6:g} MHz | {len(runs)} | {plans:,} | {min(hz):.3f}–{max(hz):.3f} |')
    lines += ['', 'Every pass completed its marker, rejected zero plans, and passed the',
              'finite/phase-continuity/jerk audit. Both planner digests match across',
              'all resets and both clocks: '+', '.join(f'`0x{x:08x}`' for x in base[0]['digests'])+'.', '',
              'The clock check compares DWT progression with one second on the host.',
              'SWD and host latency limit accuracy; this is not a scope measurement',
              'or proof of USB clock accuracy. Run passes are warm software resets,',
              'not power cycles. Supply/temperature were not swept.', '',
              '## Candidate planner: largest observed call', '',
              'Each row takes the maximum over all repetitions and reset/run passes.',
              'These are observed maxima, **not WCET bounds**. The frozen baseline',
              'solver also runs in each image; the table below shows the current solver.', '',
              '| Case | 32 MHz cycles | 48 MHz cycles | 32 MHz (ms) | 48 MHz (ms) | Speedup |',
              '|---|---:|---:|---:|---:|---:|']
    largest = [0, 0]
    for i, name in enumerate(names):
        cycles = [max(r['cases'][i]['candidate']['max_cycles'] for r in runs) for runs in (base, cand)]
        ms = [cycles[0]/32000, cycles[1]/48000]
        largest = [max(x, y) for x, y in zip(largest, ms)]
        lines.append(f'| {name} | {cycles[0]:,} | {cycles[1]:,} | {ms[0]:.4f} | {ms[1]:.4f} | {ms[0]/ms[1]:.3f}× |')
    lines += ['', f'Worst observed: **{largest[0]:.4f} ms → {largest[1]:.4f} ms**.', '',
              '## Reproduce and audit', '',
              'Compiler: PlatformIO ststm32 19.7.1, GCC Arm 7.2.1, release `-Os`, no LTO.',
              'The centered Newton tolerance and integer-seeded roots are enabled.', '',
              'Raw dumps, register snapshots, per-run JSON, OpenOCD logs, and the exact',
              'ELF files are retained in the run directories (not tracked in git).', '']
    for directory, manifest in ((baseline, bm), (candidate, cm)):
        prefix = directory/Path(manifest['runs'][0]['json']).stem
        cfgr = struct.unpack('<12I', Path(str(prefix)+'.rcc.bin').read_bytes())[2]
        acr, = struct.unpack('<I', Path(str(prefix)+'.flash.bin').read_bytes())
        pwr, _ = struct.unpack('<2I', Path(str(prefix)+'.pwr.bin').read_bytes())
        lines += [f'- `{directory}`: ELF SHA-256 `{manifest["elf_sha256"]}`.',
                  f'  RCC_CFGR=`0x{cfgr:08x}`, FLASH_ACR=`0x{acr:08x}`, PWR_CR=`0x{pwr:08x}`.']
    if previous:
        old = [json.loads(path.read_text()) for path in previous]
        if ([r['hz'] for r in old] != [32000000, 48000000] or
                old[0]['digests'] != old[1]['digests'] or
                any(r['audit_failures'] for r in old)):
            raise ValueError('Previous clock pair failed validation')
        worst = [max(row['candidate']['max_cycles'] for row in r['cases'])/r['hz']*1000 for r in old]
        lines += ['', '## Separating the solver change from the clock change', '',
                  'The first clock pair used integer-seeded roots and safeguarded Newton,',
                  'but lacked the centered-tolerance default present in the parent worktree.',
                  'Those single-pass results were saved before synchronizing that default.', '',
                  '| Build | Worst at 32 MHz (ms) | Worst at 48 MHz (ms) |',
                  '|---|---:|---:|',
                  f'| Before centered tolerance | {worst[0]:.4f} | {worst[1]:.4f} |',
                  f'| Centered tolerance | {largest[0]:.4f} | {largest[1]:.4f} |', '',
                  'Legacy solver selection was then removed. The resulting flash images',
                  'differed only in their build IDs: executable code and data were unchanged.', '']
    lines += ['', 'Before using this clock for motion, independently measure the clock and',
              'control period; recheck timers/ADC/serial timing; run sustained USB traffic',
              'with the full control ISR; measure jitter/deadlines; and test power cycles,',
              'USB reconnects, supply margins, and temperature. A CPU-only pass on one',
              'board is not a production stability claim.', '']
    return '\n'.join(lines)


def render_single(directory, qemu=None, qemu_manifest=None, comparisons=()):
    manifest, runs = load_runs(directory)
    hz = runs[0]['hz']
    if hz != 32000000:
        raise ValueError('Single-clock report currently requires 32 MHz')
    model = json.loads(qemu.read_text()) if qemu else None
    names = [r['case'] for r in runs[0]['cases']]
    if model:
        if not qemu_manifest:
            raise ValueError('QEMU workload manifest required')
        qm = json.loads(qemu_manifest.read_text())
        if (qm['cases'] != len(names) or qm['samples'] != runs[0]['repeats'] or
                qm['digests'] != runs[0]['digests']):
            raise ValueError('QEMU/hardware workload or output digests differ')
        expected = {name+suffix for name in names for suffix in ('-baseline', '-candidate')}
        if model.keys() != expected or any(g['n'] != qm['samples'] or
                                          len(g['series']) != qm['samples'] for g in model.values()):
            raise ValueError('QEMU/hardware input coverage differs')
    lines = ['# L152 planner compute time on hardware', '',
             '**CPU-only measurements, not motion/USB validation or WCET bounds.**', '',
             f'Clock: nominal **{hz/1e6:g} MHz**, HSI ×6 /3, Range 1, one flash wait state.',
             f'Completed **{len(runs)}** software reset/run passes; each ran both planners',
             f'on **{len(runs[0]["cases"])} cases × {runs[0]["repeats"]} repetitions**.',
             'No rejected plans or finite/continuity/jerk audit failures. Planner digests',
             'match across resets: '+', '.join(f'`0x{x:08x}`' for x in runs[0]['digests'])+'.', '',
             'The table shows the current Newton planner, not the frozen bisection oracle.',
             'Interrupts and SysTick were disabled; no motor IO or USB was initialized.', '',
             '| Case | Worst input | Iterations / fallbacks | Observed max (ms) |'+(' QEMU point max (ms) | QEMU upper max (ms) |' if model else ''),
             '|---|---:|---:|---:|'+('---:|---:|' if model else '')]
    largest = 0
    for i, row in enumerate(runs[0]['cases']):
        worst = max((r['cases'][i] for r in runs), key=lambda r: r['candidate']['max_cycles'])
        cycles = worst['candidate']['max_cycles']
        ms = cycles/hz*1000
        largest = max(largest, ms)
        sample = worst.get('worst_samples', {}).get('candidate', '—')
        d = worst.get('diagnostics', {})
        work = f'{d["iterations"]} / {d["fallbacks"]}' if d else '—'
        line = f'| {row["case"]} | {sample} | {work} | {ms:.4f} |'
        if model:
            group = model[row['case']+'-candidate']
            point = max(s[2] for s in group['series'])/hz*1000
            line += f' {point:.4f} | {group["cycles"]["max_hi"]/hz*1000:.4f} |'
        lines.append(line)
    checks = [r['host_checked_hz']/1e6 for r in manifest['runs']]
    lines += ['', f'Worst observed: **{largest:.4f} ms**.', '',
              f'Coarse host/DWT clock check: {min(checks):.3f}–{max(checks):.3f} MHz.',
              'Host/SWD latency limits accuracy; this is not a scope measurement.', '',
              f'Raw results: `{directory}`.',
              f'ELF SHA-256: `{manifest["elf_sha256"]}`.', '',
              'Compiler: GCC Arm 7.2.1, release `-Os`, no LTO. Integer-seeded roots',
              'and centered Newton tolerance are enabled. Software resets are not',
              'power cycles; supply and temperature were not swept.', '']
    if model:
        waits = sorted({g['cycles']['ws'] for g in model.values()})
        lines += [f'QEMU modeled flash wait states: **{waits}**; hardware uses one.',
                  'Both runners execute the same workload: cases, sample indices, solvers,',
                  'and audits. Workload dimensions and both output digests are checked',
                  'before comparison. Model point/upper columns take their maxima over',
                  'the full bench; their worst input need not be the hardware worst input.', '',
                  f'QEMU JSON SHA-256: `{hashlib.sha256(qemu.read_bytes()).hexdigest()}`.',
                  f'QEMU manifest: `{qemu_manifest}`.', '']
    if comparisons:
        lines += ['## Changes at 32 MHz', '',
                  '| Build | Worst observed (ms) | 10 ms / observed maximum |',
                  '|---|---:|---:|']
        for label, path in comparisons:
            if any(c in label for c in '|\r\n'):
                raise ValueError('Build labels must fit a Markdown cell')
            _, older = load_runs(path)
            if any(r['hz'] != hz or r['repeats'] != runs[0]['repeats'] or
                   [row['case'] for row in r['cases']] != names for r in older):
                raise ValueError('Compared hardware workloads differ')
            worst_ms = max(row['candidate']['max_cycles'] for r in older for row in r['cases'])/hz*1000
            lines.append(f'| {label} | {worst_ms:.4f} | {10/worst_ms:.3f}× |')
        lines += [f'| Current | {largest:.4f} | {10/largest:.3f}× |', '',
                  'This ratio describes isolated measured compute headroom, not a safety',
                  'factor or a scheduling guarantee with ISR/USB contention.', '']
    return '\n'.join(lines)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline', type=Path, required=True)
    p.add_argument('--candidate', type=Path, help='optional repeated 48 MHz run directory')
    p.add_argument('--qemu', type=Path, help='QEMU JSON for a single-clock report')
    p.add_argument('--qemu-manifest', type=Path, help='completed shared-workload manifest')
    p.add_argument('--compare', action='append', default=[], metavar='LABEL=DIR',
                   help='earlier 32 MHz build to include in the comparison table')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--previous', type=Path, nargs=2, metavar=('JSON32', 'JSON48'),
                   help='optional earlier 32/48 MHz pair, before centered tolerance')
    a = p.parse_args()
    if a.candidate:
        text = render(a.baseline, a.candidate, a.previous)
    else:
        if a.previous:
            p.error('--previous requires --candidate')
        comparisons = []
        for value in a.compare:
            if '=' not in value:
                p.error('--compare requires LABEL=DIR')
            label, path = value.split('=', 1)
            comparisons.append((label, Path(path)))
        text = render_single(a.baseline, a.qemu, a.qemu_manifest, comparisons)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(text)


if __name__ == '__main__':
    main()
