#!/usr/bin/env python3
"""Run disposable CPU-only L152 images through ST-LINK; never runs the servo."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import socket
import subprocess
import time

ROOT = Path(__file__).resolve().parent.parent


def symbols(elf):
    nm = Path.home()/'.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm'
    text = subprocess.check_output([nm, '-S', elf], text=True)
    return {name: (int(addr, 16), int(size, 16)) for addr, size, name in
            re.findall(r'^([0-9a-f]+) ([0-9a-f]+) [BbDd] (\w+)$', text, re.M)}


class Tcl:
    def __init__(self):
        self.sock = socket.create_connection(('127.0.0.1', 6666), timeout=15)

    def call(self, command):
        self.sock.sendall(command.encode()+b'\x1a')
        data = b''
        while not data.endswith(b'\x1a'):
            chunk = self.sock.recv(65536)
            if not chunk:
                raise RuntimeError('OpenOCD connection closed')
            data += chunk
        return data[:-1].decode().strip()

    def words(self, address, count):
        text = self.call(f'read_memory {address} 32 {count}')
        try:
            words = [int(v, 0) for v in text.split()]
        except ValueError as exc:
            raise RuntimeError(text) from exc
        if len(words) != count:
            raise RuntimeError(f'Short SWD read: {text}')
        return words


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf', type=Path, required=True)
    p.add_argument('--env', choices=('motion_bench_l152',), required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--runs', type=int, default=1)
    p.add_argument('--timeout', type=float, default=240)
    p.add_argument('--amplifier-disabled', action='store_true', required=True,
                   help='confirm amplifier is physically inhibited; pins remain floating')
    a = p.parse_args()
    if a.runs < 1 or a.timeout <= 0:
        p.error('positive runs and timeout required')
    a.out.mkdir(parents=True, exist_ok=True)
    elf = a.out/'firmware.elf'
    elf.write_bytes(a.elf.read_bytes())
    sym = symbols(elf)
    address, size = sym['motionBenchmark']
    audit, _ = sym['motionBenchmarkAuditFailures']
    if sym['motionBenchmarkDigests'] != (audit+4, 8):
        raise SystemExit('Audit fields are not contiguous')
    case_source = (ROOT/'firmware/test/support/MotionBenchCases.h').read_text()
    samples = int(re.search(r'#define MOTION_BENCH_SAMPLES (\d+)', case_source)[1])
    cases = len(re.findall(r'\{"([^"]+)"', case_source))
    metadata = dict(elf_sha256=hashlib.sha256(elf.read_bytes()).hexdigest(),
                    workload=dict(cases=cases, samples=samples), runs=[])
    with (a.out/'openocd.log').open('w') as log:
        proc = subprocess.Popen(['openocd', '-f', 'interface/stlink.cfg', '-f',
                                 'target/stm32l1.cfg', '-c', 'reset_config none; init'],
                                stdout=log, stderr=log)
        try:
            for attempt in range(50):
                try:
                    rpc = Tcl()
                    break
                except OSError:
                    if proc.poll() is not None:
                        raise RuntimeError('OpenOCD failed; see openocd.log')
                    time.sleep(.1)
            else:
                raise RuntimeError('OpenOCD did not start')
            # Check program/verify failures explicitly; a Tcl catch is not a pass.
            response = rpc.call(f'catch {{program {{{elf.resolve()}}} verify}} result; set result')
            if response:
                raise RuntimeError(f'Programming failed: {response}')
            for run in range(a.runs):
                prefix = a.out/f'run-{run+1:02d}'
                # A completed marker in retained SRAM must not pass a new run
                # before startup has cleared BSS.
                rpc.call('reset halt')
                rpc.call(f'mww {address} 0')
                rpc.call('resume')
                started = time.monotonic()
                while True:
                    header = rpc.words(address, 5)
                    if header[4] == 0xffffffff:
                        raise RuntimeError('Firmware Error_Handler')
                    if header[0] == 0x4d4f544e and header[4] == 0:
                        break
                    if time.monotonic()-started > a.timeout:
                        raise TimeoutError(f'Incomplete benchmark: {header}')
                    time.sleep(1)
                elapsed = time.monotonic()-started
                rpc.call('halt')
                for suffix, addr, length in [('bin', address, size), ('audit.bin', audit, 12),
                                             ('rcc.bin', 0x40023800, 48),
                                             ('flash.bin', 0x40023c00, 4),
                                             ('pwr.bin', 0x40007000, 8)]:
                    path = Path(str(prefix)+'.'+suffix).resolve()
                    response = rpc.call(f'dump_image {{{path}}} {addr} {length}')
                    if not path.exists() or path.stat().st_size != length:
                        raise RuntimeError(f'Dump failed: {response}')
                detail_args = []
                if 'motionBenchmarkDetails' in sym:
                    detail_address, detail_size = sym['motionBenchmarkDetails']
                    detail_path = Path(str(prefix)+'.details.bin').resolve()
                    rpc.call(f'dump_image {{{detail_path}}} {detail_address} {detail_size}')
                    if not detail_path.exists() or detail_path.stat().st_size != detail_size:
                        raise RuntimeError('Details dump failed')
                    detail_args = ['--details', str(detail_path)]
                cfgr = rpc.words(0x40023808, 1)[0]
                acr = rpc.words(0x40023c00, 1)[0]
                pwr = rpc.words(0x40007000, 1)[0]
                expected_cfgr = 0x0088000f
                if ((cfgr & 0x00fd3fff) != expected_cfgr or acr & 7 != 7 or
                        pwr & 0x1800 != 0x800):
                    raise RuntimeError(f'Clock/flash/voltage registers differ: {cfgr:x}, {acr:x}, {pwr:x}')
                rpc.call('resume')
                # Independent coarse frequency check against the host clock.
                # SWD/host latency limits accuracy; not a scope/USB calibration.
                t0 = time.monotonic()
                c0 = rpc.words(0xe0001004, 1)[0]
                time.sleep(1)
                c1 = rpc.words(0xe0001004, 1)[0]
                dt = time.monotonic()-t0
                measured_hz = ((c1-c0) & 0xffffffff)/dt
                output = Path(str(prefix)+'.json')
                subprocess.run(['python3', str(ROOT/'tools/read_motion_benchmark.py'),
                                '--env', a.env, '--elf', str(elf), '--dump', str(prefix)+'.bin',
                                '--audit', str(prefix)+'.audit.bin', '--out', str(output),
                                *detail_args], check=True)
                result = json.loads(output.read_text())
                if result['repeats'] != samples or len(result['cases']) != cases:
                    raise RuntimeError('Firmware did not run the shared bench workload')
                expected = 32000000
                if result['hz'] != expected or abs(measured_hz/expected-1) > .05:
                    raise RuntimeError(f'Clock check failed: nominal={result["hz"]}, host={measured_hz}')
                if metadata['runs']:
                    previous = json.loads((a.out/metadata['runs'][0]['json']).read_text())
                    if result['digests'] != previous['digests']:
                        raise RuntimeError('Planner digests changed between resets')
                metadata['runs'].append(dict(json=output.name, elapsed_seconds=elapsed,
                                             host_checked_hz=measured_hz))
                (a.out/'runs.json').write_text(json.dumps(metadata, indent=2)+'\n')
                print(f'Run {run+1}: PASS; {elapsed:.2f}s; host check {measured_hz/1e6:.3f} MHz', flush=True)
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


if __name__ == '__main__':
    main()
