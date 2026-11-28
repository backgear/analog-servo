#!/bin/sh
# ELF OUTPUT_PREFIX -> .out (semihosting output), .json (modeled counts).
set -eu
if [ "$#" -ne 2 ]; then echo "usage: $0 ELF OUTPUT_PREFIX" >&2; exit 2; fi
QB=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
export PATH="${QB_TOOLCHAIN:-$HOME/.platformio/packages/toolchain-gccarmnoneeabi/bin}:$PATH"
# One conservative comparison setting, not a claim about both boards' registers.
# F103 @72 MHz uses 2 WS; L152 @32 MHz firmware uses 1 WS. Model 2 for both
# to avoid multiplying benchmark environments; override for RAM/exact studies.
WS=${QB_WS:-2}
mkdir -p "$(dirname -- "$2")"
rm -f "$2.out" "$2.json"
trap '[ -n "${KEEP_LOG:-}" ] || rm -f "$2.log"' EXIT
# Propagate timeout, fault, and simulator failures; never publish partial counts.
timeout "${QB_TIMEOUT:-120}" "${QB_QEMU:-qemu-system-arm}" -M mps2-an385 \
    -display none -monitor none -serial none \
    -chardev "file,id=semi,path=$2.out" \
    -semihosting-config enable=on,target=native,chardev=semi \
    -kernel "$1" -accel tcg,one-insn-per-tb=on -d exec,nochain -D "$2.log"
python3 -I "$QB/count.py" "$1" "$2.log" "$2.out" --ws "$WS" > "$2.json.tmp"
mv "$2.json.tmp" "$2.json"
