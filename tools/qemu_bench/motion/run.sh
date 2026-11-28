#!/usr/bin/env bash
# Run the shared bench, not a runner-specific subset. OUTPUT is Markdown.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
# Match ststm32@19.7.1. PlatformIO may use the unsuffixed package path
# when only one compiler is installed; never silently pick another version.
if [[ -z ${QB_TOOLCHAIN:-} ]]; then
    for package in toolchain-gccarmnoneeabi@1.70201.0 toolchain-gccarmnoneeabi; do
        candidate=$HOME/.platformio/packages/$package/bin
        if [[ -x $candidate/arm-none-eabi-gcc ]] &&
           [[ $("$candidate/arm-none-eabi-gcc" -dumpversion) == 7.2.1 ]]; then
            export QB_TOOLCHAIN=$candidate
            break
        fi
    done
fi
: "${QB_TOOLCHAIN:?Build firmware first to install GCC 7.2.1, or set QB_TOOLCHAIN explicitly}"
export QB_CC=${QB_CC:-$QB_TOOLCHAIN/arm-none-eabi-gcc}
source "$HERE/../env.sh"
export QB_WS=${QB_WS:-1} # the L152 bench actually uses one flash wait state
BUILD=${QB_MOTION_BUILD:-/tmp/servo-motion-qemu}
OUTPUT=${1:-$REPO/benchmarks/motion-qemu.md}
mkdir -p "$BUILD"
rm -f "$BUILD/motion.json" "$BUILD/manifest.json"
# Long runs must not claim source hashes from edits made after compilation.
SNAP="$BUILD/source/firmware"
mkdir -p "$SNAP/include" "$SNAP/src" "$SNAP/test/support"
cp "$FW/include/"*.h "$SNAP/include/"
cp "$FW/src/MotionReference.c" "$FW/src/MotionRoots.c" "$FW/src/IntSqrt.c" "$SNAP/src/"
cp "$FW/test/support/MotionBaseline.c" "$FW/test/support/MotionBenchCases.h" "$SNAP/test/support/"
cp "$HERE/bench.c" "$BUILD/source/bench.c"
INCLUDES=(-I"$SNAP/include" -I"$SNAP/test/support")
qb_link "$BUILD/motion.elf" "${INCLUDES[@]}" "$BUILD/source/bench.c" \
    "$SNAP/src/MotionReference.c" "$SNAP/src/MotionRoots.c" "$SNAP/src/IntSqrt.c"
"$QB/run_fast.sh" "$BUILD/motion.elf" "$BUILD/motion"
python3 - "$BUILD" "$SNAP" <<'PY'
import hashlib
import json
from pathlib import Path
import re
import sys
build, firmware = map(Path, sys.argv[1:])
groups = json.loads((build/'motion.json').read_text())
header = (firmware/'test/support/MotionBenchCases.h').read_text()
names = re.findall(r'\{"([^"]+)"', header)
samples = int(re.search(r'#define MOTION_BENCH_SAMPLES (\d+)', header)[1])
expected = {name+suffix for name in names for suffix in ('-baseline', '-candidate')}
if groups.keys() != expected or any(g['n'] != samples for g in groups.values()):
    raise SystemExit('QEMU did not run the shared bench workload')
markers = re.findall(r'^# bench (\d+) (\d+) (\d+) (\d+)$', (build/'motion.out').read_text(), re.M)
if len(markers) != 1 or list(map(int, markers[0][:2])) != [len(names), samples]:
    raise SystemExit('Missing completed bench audit/digest marker')
manifest = dict(cases=len(names), samples=samples, digests=list(map(int, markers[0][2:])),
                elf_sha256=hashlib.sha256((build/'motion.elf').read_bytes()).hexdigest(),
                json_sha256=hashlib.sha256((build/'motion.json').read_bytes()).hexdigest(),
                bench_sha256=hashlib.sha256((build/'source/bench.c').read_bytes()).hexdigest(),
                sources={})
for name in ('test/support/MotionBenchCases.h', 'test/support/MotionBaseline.c',
             'src/MotionReference.c', 'src/MotionRoots.c', 'src/IntSqrt.c',
             'include/Motion.h', 'include/MotionRoots.h', 'include/MotionProfile.h',
             'include/MotionDiagnostics.h', 'include/IntSqrt.h'):
    manifest['sources'][name] = hashlib.sha256((firmware/name).read_bytes()).hexdigest()
(build/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
PY
python3 "$QB/report.py" "$BUILD/motion.json" --mhz 32 --budget-ms 10 --budget-match=-candidate \
    --title 'Shared planner bench: Cortex-M3 at 32 MHz' \
    --elf "$BUILD/motion.elf" --compiler "$("$QB_CC" --version | head -1) -Os" \
    --revision "snapshot manifest SHA-256 $(sha256sum "$BUILD/manifest.json" | cut -d' ' -f1)" \
    --output "$OUTPUT"
printf 'Wrote %s\n' "$OUTPUT"
