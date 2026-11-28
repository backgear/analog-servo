# Source from bash. No LTO: keep disassembly and debugger behavior readable.
QB=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$QB/../.." && pwd)
FW=$REPO/firmware
export PATH="${QB_TOOLCHAIN:-$HOME/.platformio/packages/toolchain-gccarmnoneeabi/bin}:$PATH"
QB_CC=${QB_CC:-arm-none-eabi-gcc}
QB_CFLAGS="-mcpu=cortex-m3 -mthumb -Os -g -fno-lto -ffunction-sections -fdata-sections"
qb_link() {
    local out=$1
    shift
    "$QB_CC" $QB_CFLAGS -T "$QB/link.ld" -nostartfiles --specs=nano.specs \
        -Wl,--gc-sections "$QB/start.c" "$@" -o "$out" -lm
}
