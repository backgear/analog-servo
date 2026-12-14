"""Host-only checks for hardware benchmark reporting; no probe access."""
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import unittest

from l152_benchmark_report import load_runs, render, render_single


class ReportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base = self.fixture('base', 32000000)
        self.cand = self.fixture('cand', 48000000)

    def fixture(self, name, hz):
        directory = Path(self.temp.name)/name
        directory.mkdir()
        (directory/'firmware.elf').write_bytes(b'fixture ELF')
        digest = hashlib.sha256(b'fixture ELF').hexdigest()
        timing = dict(min_cycles=90, max_cycles=120, mean_cycles=100, max_us=120/hz*1e6)
        result = dict(elf_sha256=digest, hz=hz, repeats=256, audit_failures=0,
                      digests=[123, 456], cases=[dict(case='rest', baseline=timing, candidate=timing)])
        (directory/'run-01.json').write_text(json.dumps(result))
        (directory/'runs.json').write_text(json.dumps(dict(elf_sha256=digest,
            runs=[dict(json='run-01.json', elapsed_seconds=1, host_checked_hz=hz)])))
        (directory/'run-01.rcc.bin').write_bytes(struct.pack('<12I', *([0]*12)))
        (directory/'run-01.flash.bin').write_bytes(struct.pack('<I', 7))
        (directory/'run-01.pwr.bin').write_bytes(struct.pack('<2I', 0x800, 8))
        return directory

    def change(self, field, value):
        path = self.cand/'run-01.json'
        result = json.loads(path.read_text())
        result[field] = value
        path.write_text(json.dumps(result))

    def test_report(self):
        text = render(self.base, self.cand)
        self.assertIn('1.500×', text)
        self.assertIn('not WCET', text)
        self.assertIn('not power cycles', text)

    def test_single_clock_report(self):
        text = render_single(self.base)
        self.assertIn('Observed max (ms)', text)
        self.assertIn('not motion/USB validation', text)

    def qemu_fixture(self):
        path = Path(self.temp.name)/'qemu.json'
        group = dict(n=256, cycles=dict(ws=1, max_hi=180), series=[[80, 100, 150, 180]]*256)
        path.write_text(json.dumps({'rest-candidate': group, 'rest-baseline': group}))
        manifest = Path(self.temp.name)/'manifest.json'
        manifest.write_text(json.dumps(dict(cases=1, samples=256, digests=[123, 456])))
        return path, manifest

    def test_qemu_comparison(self):
        path, manifest = self.qemu_fixture()
        text = render_single(self.base, path, manifest)
        self.assertIn('QEMU upper max (ms)', text)
        self.assertIn('same workload', text)

    def test_qemu_requires_manifest(self):
        path, _ = self.qemu_fixture()
        with self.assertRaisesRegex(ValueError, 'manifest required'):
            render_single(self.base, path)

    def test_qemu_rejects_subset(self):
        path, manifest = self.qemu_fixture()
        groups = json.loads(path.read_text())
        groups['rest-candidate']['n'] = 8
        path.write_text(json.dumps(groups))
        with self.assertRaisesRegex(ValueError, 'input coverage differs'):
            render_single(self.base, path, manifest)

    def test_qemu_rejects_wrong_digests(self):
        path, manifest = self.qemu_fixture()
        manifest.write_text(json.dumps(dict(cases=1, samples=256, digests=[123, 789])))
        with self.assertRaisesRegex(ValueError, 'output digests differ'):
            render_single(self.base, path, manifest)

    def test_build_comparison(self):
        text = render_single(self.base, comparisons=[('Original', self.base)])
        self.assertIn('| Original |', text)
        self.assertIn('not a safety', text)

    def test_digest_mismatch(self):
        self.change('digests', [123, 789])
        with self.assertRaisesRegex(ValueError, 'digests differ'):
            render(self.base, self.cand)

    def test_audit_failure(self):
        self.change('audit_failures', 1)
        with self.assertRaisesRegex(ValueError, 'failed audit'):
            load_runs(self.cand)

    def test_wrong_clock(self):
        self.change('hz', 32000000)
        with self.assertRaisesRegex(ValueError, 'Expected a 32'):
            render(self.base, self.cand)

    def test_wrong_elf(self):
        (self.cand/'firmware.elf').write_bytes(b'wrong')
        with self.assertRaisesRegex(ValueError, 'ELF hash'):
            load_runs(self.cand)

    def test_empty(self):
        path = self.cand/'runs.json'
        manifest = json.loads(path.read_text())
        manifest['runs'] = []
        path.write_text(json.dumps(manifest))
        with self.assertRaisesRegex(ValueError, 'No completed'):
            load_runs(self.cand)

    def test_changed_results_between_resets(self):
        self.change('digests', [456, 789])
        path = self.cand/'runs.json'
        manifest = json.loads(path.read_text())
        other = json.loads((self.cand/'run-01.json').read_text())
        other['digests'] = [123, 456]
        (self.cand/'run-02.json').write_text(json.dumps(other))
        manifest['runs'].append(dict(json='run-02.json'))
        path.write_text(json.dumps(manifest))
        with self.assertRaisesRegex(ValueError, 'changed between resets'):
            load_runs(self.cand)


if __name__ == '__main__':
    unittest.main()
