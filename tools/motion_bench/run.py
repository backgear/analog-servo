#!/usr/bin/env python3
"""Run the shared servo workload with an external ittybench checkout."""
import argparse
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SOURCES = (
    'test/support/MotionBenchCases.h', 'test/support/MotionBaseline.c',
    'src/MotionReference.c', 'src/MotionRoots.c', 'src/IntSqrt.c',
    'include/Motion.h', 'include/MotionRoots.h', 'include/MotionProfile.h',
    'include/MotionDiagnostics.h', 'include/IntSqrt.h', 'include/MotionRange.h',
    'include/SoftDoublePredicates.h',
)


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def rust_sources(harness):
    crate = harness.parent / 'rust/count_rust'
    if not (crate / 'Cargo.toml').is_file():
        return []
    return [crate / 'Cargo.toml', crate / 'Cargo.lock'] + sorted(
        p for p in (crate / 'src').rglob('*') if p.is_file())


def harness_hashes(harness):
    hashes = {p.name: sha(p) for p in harness.iterdir()
              if p.is_file() and p.suffix in ('.py', '.c', '.sh', '.ld')}
    hashes.update({str(p.relative_to(harness.parent)): sha(p) for p in rust_sources(harness)})
    return hashes


def snapshot_harness(upstream, destination):
    before = harness_hashes(upstream)
    shutil.copytree(upstream, destination, ignore=shutil.ignore_patterns('__pycache__'))
    # Keep the upstream layout so count.py can find its native replay helper.
    # Copy source only: Cargo builds it locally; target/ is not run provenance.
    for source in rust_sources(upstream):
        target = destination.parent / source.relative_to(upstream.parent)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
    copied = harness_hashes(destination)
    if before != copied or before != harness_hashes(upstream):
        raise ValueError('ittybench changed while snapshotting; retry the run')
    return copied


def workload(header):
    names = re.findall(r'\{"([^"]+)"', header)
    samples = int(re.search(r'#define MOTION_BENCH_SAMPLES (\d+)', header)[1])
    if not names or len(names) != len(set(names)) or any(
            not re.fullmatch(r'[a-zA-Z0-9_-]+', name) for name in names):
        raise ValueError('Invalid shared workload names')
    return names, samples


def selected_cases(names, requested):
    if not requested:
        return list(enumerate(names))
    unknown = set(requested) - set(names)
    if unknown:
        raise ValueError('Unknown case(s): ' + ', '.join(sorted(unknown)) +
                         '; available: ' + ', '.join(names))
    if len(set(requested)) != len(requested):
        raise ValueError('Repeated case name')
    return [(i, name) for i, name in enumerate(names) if name in requested]


def experiment_define(value):
    if not re.fullmatch(r'[A-Za-z_]\w*=[0-9]+', value):
        raise argparse.ArgumentTypeError('expected NAME=INTEGER')
    return value


def completed_case(groups, output, index, name, samples, compare_baseline=False):
    suffixes = ('-baseline', '-candidate') if compare_baseline else ('-candidate',)
    expected = {name + suffix for suffix in suffixes}
    if groups.keys() != expected or any(g['n'] != samples for g in groups.values()):
        raise ValueError('ittybench did not run the shared case workload')
    markers = re.findall(r'^# bench (\d+) (\d+) (\d+) (\d+)$', output, re.M)
    if len(markers) != 1 or list(map(int, markers[0][:2])) != [index, samples]:
        raise ValueError('Missing completed case audit/digest marker')
    return list(map(int, markers[0][2:]))


def compiler(toolchain):
    if toolchain:
        cc = Path(toolchain).expanduser().resolve() / 'arm-none-eabi-gcc'
    else:
        packages = Path.home() / '.platformio/packages'
        candidates = [packages / p / 'bin/arm-none-eabi-gcc' for p in (
            'toolchain-gccarmnoneeabi@1.70201.0', 'toolchain-gccarmnoneeabi')]
        cc = next((p for p in candidates if p.exists() and
                   subprocess.check_output([str(p), '-dumpversion'], text=True).strip()
                   == '7.2.1'), None)
    if cc is None or not cc.is_file():
        raise ValueError('Set --toolchain to the bin directory of GCC Arm 7.2.1')
    if subprocess.check_output([str(cc), '-dumpversion'], text=True).strip() != '7.2.1':
        raise ValueError('The L152 comparison requires GCC Arm 7.2.1')
    return cc


def replay_case(harness, prefix, ws, env):
    """Publish a flamegraph only after replay agrees with the plugin counts."""
    html = prefix.with_suffix('.html')
    partial = prefix.with_suffix('.html.tmp')
    with prefix.with_suffix('.replayed.json').open('w') as stream:
        subprocess.run(['python3', str(harness / 'count.py'), str(prefix.with_suffix('.elf')), '-',
                        str(prefix.with_suffix('.out')), '--cpu', 'm3', '--ws', str(ws),
                        '--pc-trace', str(prefix.with_suffix('.pcs')), '--flamegraph',
                        str(partial)], stdout=stream, check=True, env=env)
    if prefix.with_suffix('.json').read_bytes() != prefix.with_suffix('.replayed.json').read_bytes():
        partial.unlink(missing_ok=True)
        raise ValueError(f'Trace replay differs from plugin counts: {prefix.name}')
    partial.replace(html)
    hashes = {ext: sha(prefix.with_suffix('.' + ext)) for ext in ('elf', 'pcs', 'json', 'html')}
    print(f'Replay verified: {prefix.name} -> {html}', flush=True)
    return hashes


class Replays:
    """Bound collected-but-unverified cases, not just active worker threads."""
    def __init__(self, executor, jobs):
        self.executor = executor
        self.jobs = jobs
        self.pending = {}
        self.artifacts = {}

    def collect(self, block=False):
        if not self.pending:
            return
        done, _ = wait(self.pending, timeout=None if block else 0,
                       return_when=FIRST_COMPLETED)
        for future in done:
            name = self.pending.pop(future)
            self.artifacts[name] = future.result()

    def room(self):
        self.collect()
        while len(self.pending) >= self.jobs:
            self.collect(block=True)

    def submit(self, name, *args):
        self.pending[self.executor.submit(replay_case, *args)] = name

    def finish(self):
        while self.pending:
            self.collect(block=True)
        return self.artifacts


def positive_int(value):
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError('must be at least 1')
    return number


def run(args):
    harness = args.ittybench.expanduser().resolve() / 'harness'
    for file in ('start.c', 'link.ld', 'run_fast.sh', 'count.py', 'report.py'):
        if not (harness / file).is_file():
            raise ValueError(f'Missing ittybench dependency: {harness / file}')
    upstream_harness = harness
    cc = compiler(args.toolchain)
    env = dict(os.environ)
    # These names belong to ittybench's process interface, not a local harness.
    for key in tuple(env):
        if key.startswith('QB_'):
            del env[key]
    env.update(QB_CPU='m3', QB_WS=str(args.ws), QB_TOOLCHAIN=str(cc.parent),
               QB_TIMEOUT=str(args.timeout), PATH=str(cc.parent) + os.pathsep + env['PATH'])
    if args.qemu:
        env['QB_QEMU'] = args.qemu
    args.build.mkdir(parents=True, exist_ok=True)
    # Never mix stale traces or a partial run with a previously completed manifest.
    for file in ('manifest.json', 'motion.json'):
        (args.build / file).unlink(missing_ok=True)
    build = Path(tempfile.mkdtemp(prefix='run-', dir=args.build)).resolve()
    # This is run provenance, not a maintained local harness fork. Copy before
    # spawning workers so concurrent upstream edits cannot mix model versions.
    harness = build / 'source/ittybench/harness'
    harness_sources = snapshot_harness(upstream_harness, harness)
    print(f'Run directory: {build}', flush=True)
    snap = build / 'source/firmware'
    for name in SOURCES:
        dest = snap / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / 'firmware' / name, dest)
    shutil.copy2(HERE / 'bench.c', build / 'source/bench.c')
    names, samples = workload((snap / SOURCES[0]).read_text())
    cases = selected_cases(names, args.case)
    if args.output is None:
        args.output = args.build / 'report.md' if args.case else ROOT / 'benchmarks/motion-qemu.md'
    digests = [2166136261, 2166136261]
    combined = {}
    with ThreadPoolExecutor(max_workers=args.jobs) as executor:
        replays = Replays(executor, args.jobs)
        try:
            for ordinal, (index, name) in enumerate(cases):
                # Reserve room before collecting another potentially GB-sized trace.
                replays.room()
                prefix = build / name
                elf = prefix.with_suffix('.elf')
                command = [str(cc), '-mcpu=cortex-m3', '-mfloat-abi=soft', '-mthumb', '-Os',
                           '-g', '-fno-lto', '-ffunction-sections', '-fdata-sections',
                           '-T', str(harness / 'link.ld'), '-nostartfiles', '--specs=nano.specs',
                           '-Wl,--gc-sections', f'-DBENCH_CASE={index}',
                           f'-DBENCH_COMPARE_BASELINE={int(args.compare_baseline)}',
                           f'-DBENCH_DIGEST_0={digests[0]}U', f'-DBENCH_DIGEST_1={digests[1]}U',
                           '-I' + str(snap / 'include'), '-I' + str(snap / 'test/support'),
                           str(harness / 'start.c'), str(build / 'source/bench.c')]
                command += ['-D' + define for define in args.define]
                command += [str(snap / source) for source in SOURCES[2:5]]
                subprocess.run(command + ['-o', str(elf), '-lm'], check=True, env=env)
                trace = prefix.with_suffix('.pcs')
                print(f'Collecting {ordinal + 1}/{len(cases)}: {name}', flush=True)
                subprocess.run([str(harness / 'run_fast.sh'), str(elf), str(prefix)],
                               check=True, env=dict(env, QB_PC_TRACE=str(trace)))
                groups = json.loads(prefix.with_suffix('.json').read_text())
                digests = completed_case(groups, prefix.with_suffix('.out').read_text(),
                                         index, name, samples, args.compare_baseline)
                combined.update(groups)
                replays.submit(name, harness, prefix, args.ws, env)
            artifacts = replays.finish()
        except BaseException:
            # Running subprocesses finish under the executor's context manager;
            # queued work is cancelled and no completion manifest is published.
            for future in replays.pending:
                future.cancel()
            raise
    counts = build / 'motion.json'
    counts.write_text(json.dumps(combined, indent=2) + '\n')
    if harness_hashes(harness) != harness_sources:
        raise ValueError('ittybench sources changed during the run; refusing mixed provenance')
    solvers = ['baseline', 'candidate'] if args.compare_baseline else ['candidate']
    manifest = dict(cases=len(cases), case_names=[name for _, name in cases],
                    case_indices=[index for index, _ in cases],
                    full_workload=len(cases) == len(names), defines=args.define,
                    samples=samples, solvers=solvers,
                    digests=digests if args.compare_baseline else [digests[1]],
                    json_sha256=sha(counts), bench_sha256=sha(build / 'source/bench.c'),
                    sources={name: sha(snap / name) for name in SOURCES},
                    artifacts=artifacts, run_directory=str(build),
                    ittybench=str(upstream_harness.parent), jobs=args.jobs,
                    harness_sources=harness_sources)
    (build / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(['python3', str(harness / 'report.py'), str(counts), '--mhz', '32',
                    '--budget-ms', '10', '--budget-match=-candidate', '--title',
                    'Shared planner bench: Cortex-M3 at 32 MHz', '--compiler',
                    subprocess.check_output([str(cc), '--version'], text=True).splitlines()[0] + ' -Os',
                    '--revision', 'snapshot manifest SHA-256 ' + sha(build / 'manifest.json'),
                    '--output', str(args.output)], check=True, env=env)
    for file in ('motion.json', 'manifest.json'):
        shutil.copy2(build / file, args.build / file)
    print(f'Wrote {args.output}\nTraces and flamegraphs: {build}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', nargs='?', type=Path)
    parser.add_argument('--case', action='append', default=[],
                        help='shared workload case name (repeatable; default: all)')
    parser.add_argument('--define', action='append', type=experiment_define, default=[],
                        help='experimental compile definition NAME=INTEGER (repeatable)')
    parser.add_argument('--ittybench', type=Path, default=Path(os.environ.get('ITTYBENCH_ROOT', '~/ittybench')))
    parser.add_argument('--build', type=Path, default=Path('/tmp/servo-motion-qemu'))
    parser.add_argument('--toolchain', help='GCC Arm 7.2.1 bin directory (otherwise use PlatformIO)')
    parser.add_argument('--compare-baseline', action='store_true',
                        help='also measure the frozen original solver (default: optimized only)')
    parser.add_argument('--jobs', type=positive_int, default=4,
                        help='maximum cases in collection/replay at once (default: 4)')
    parser.add_argument('--ws', type=int, choices=range(8), default=1)
    parser.add_argument('--timeout', type=int, default=900, help='QEMU timeout per case, in seconds')
    parser.add_argument('--qemu', help='QEMU executable')
    args = parser.parse_args()
    try:
        run(args)
    except (ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
