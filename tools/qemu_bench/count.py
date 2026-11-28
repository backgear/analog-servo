"""Count executed instructions, and estimate a Cortex-M3 cycle band, for each
region between mark_begin()/mark_end() in a qemu '-d exec,nochain'
one-insn-per-tb trace.

  count.py ELF TRACE SEMIHOST_OUT [--ws N] > result.json

Region names come, in order, from the program's semihosting stdout: one
"name [count]" line per group of regions.

The cycle band:
qemu has no timing model, so each executed instruction gets a [lo, hi]
cycle cost, plus a single "est" point inside it (see P_EST below), from the Cortex-M3 instruction timing table (ARM DDI 0337,
"Cortex-M3 instruction set summary"). The trace supplies what a static
count can't: whether each branch was taken (the next PC isn't the next
instruction), and which instructions sit in an IT block. What stays a
range:
  - UDIV/SDIV  2..12   early exit depends on operand values (not traced)
  - UMULL etc  3..5    likewise
  - LDR/STR    1..2    1 when pipelined behind another load/store single
  - refill P   1..3    pipeline refill after a taken branch or PC write
  - IT         0..1    may fold into the previous instruction
  - in an IT block, a failed-condition instruction costs 1 (lo end)
  - literal-pool loads from flash add 0..ws on the upper end

Flash wait states (--ws N; F103 @72 MHz: 2, L152 @32 MHz: 1, 0 = run from
RAM) are modeled, not banded. Flash is read in 64-bit lines into a
two-line prefetch buffer (F103 RM0008 "Prefetch buffer"; L1 with ACC64
and PRFTEN set). An instruction in a buffered line costs nothing extra.
Using a line starts the fetch of the next line in the background, which
takes ws+1 cycles. A sequential instruction waits only for whatever
remains of that time. A jump to a line not in the buffer stalls ws
cycles (the 1-cycle fetch is already in the instruction cost). The model
clock advances by the lo cost, so these stalls are an upper estimate,
and the same stall is added to both ends of the band.

Calibrate against DWT CYCCNT on a board before trusting absolute numbers.
"""
import argparse
import bisect, collections, json, re, struct, subprocess, sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('elf')
parser.add_argument('log')
parser.add_argument('out')
parser.add_argument('--ws', type=int, choices=(0, 1, 2), default=2,
                    help='modeled wait states; 2 is conservative for both boards')
parser.add_argument('--export-model', help='write instruction cost tables for the fast QEMU plugin')
parser.add_argument('--binary', help='read aggregated regions from the fast QEMU plugin')
args = parser.parse_args()
elf, log, out, WS = args.elf, args.log, args.out, args.ws

nm = subprocess.run(["arm-none-eabi-nm", "-n", elf], capture_output=True, text=True, check=True).stdout
syms = sorted((int(a, 16) & ~1, n) for a, t, n in (l.split() for l in nm.splitlines() if len(l.split()) == 3) if t in "tTW")
addr = {n: a for a, n in syms}
B, E = addr["mark_begin"], addr["mark_end"]
starts = [a for a, _ in syms]
def sym(pc): return syms[bisect.bisect_right(starts, pc) - 1][1]

# PC -> (mnemonic, operands, size) from the disassembly
dis = subprocess.run(["arm-none-eabi-objdump", "-d", elf], capture_output=True, text=True, check=True).stdout
insn_re = re.compile(r"^\s*([0-9a-f]+):\t([0-9a-f]{4}(?: [0-9a-f]{4})?)\s*\t(\S+)\s*(.*)$")
insns = {}
for line in dis.splitlines():
    m = insn_re.match(line)
    if m: insns[int(m.group(1), 16)] = (m.group(3), m.group(4), len(m.group(2).replace(" ", "")) // 2)

CONDS = "eq ne cs hs cc lo mi pl vs vc hi ls ge lt gt le al".split()
CBRANCH = {"b" + c for c in CONDS}
P = (1, 3)                                       # pipeline refill, lo..hi
LINE = 8                                         # flash fetch line, bytes

def base(mn):
    return mn.split(".")[0]                      # drop .w / .n

def regs(ops):
    m = re.search(r"\{([^}]*)\}", ops)
    if not m: return 0, False
    n, pc = 0, False
    for part in m.group(1).split(","):
        part = part.strip()
        if "-" in part:
            a, b = (int(x.strip()[1:]) for x in part.split("-")); n += b - a + 1
        else:
            n += 1; pc |= part == "pc"
    return n, pc

def writes_pc(ops):
    return ops.split(",")[0].strip() == "pc"

# Point estimate ("est"): one fixed choice inside each range, so a chart can
# show a single cycle-shaped line. UDIV/SDIV 6, UMULL/SMULL 4, UMLAL/SMLAL
# 5, refill 2, IT 1, literal loads pay the wait states, IT-block
# instructions are assumed to execute. Same rules before and after a
# change, so ratios stay fair; absolute values need a DWT check.
P_EST = 2

def cost(mn, ops, taken, prev_ls, in_it):
    """(lo, est, hi) cycles for one executed instruction."""
    b = base(mn)
    if in_it and len(b) > 2 and b[-2:] in CONDS:  # popgt -> pop, bleq -> bl
        b = b[:-2]
    if b in ("b", "bl", "bx", "blx") or b in CBRANCH or b in ("cbz", "cbnz"):
        return (1 + P[0], 1 + P_EST, 1 + P[1]) if taken else (1, 1, 1)
    if b in ("tbb", "tbh"): return (2 + P[0], 2 + P_EST, 2 + P[1])
    if b.startswith("it"): return (0, 1, 1)
    if b in ("udiv", "sdiv"): lo, est, hi = 2, 6, 12
    elif b in ("umull", "smull"): lo, est, hi = 3, 4, 5
    elif b in ("umlal", "smlal"): lo, est, hi = 4, 5, 7
    elif b in ("mla", "mls"): lo = est = hi = 2
    elif b in ("ldrd", "strd"): lo = est = hi = 3
    elif b in ("push", "pop") or b.startswith(("ldm", "stm")):
        n, pc = regs(ops); lo = est = hi = 1 + n
        if pc: lo, est, hi = lo + P[0], est + P_EST, hi + P[1]
    elif b.startswith(("ldr", "str")):
        lo = est = (1 if prev_ls else 2); hi = 2
        if b.startswith("ldr") and ("[pc" in ops or re.search(r"<[^>]*>$", ops)):
            est += WS; hi += WS                  # literal pool: data read from flash
        if b.startswith("ldr") and writes_pc(ops): lo, est, hi = lo + P[0], est + P_EST, hi + P[1]
    else:
        lo = est = hi = 1
        if writes_pc(ops) and not b.startswith(("cmp", "cmn", "tst", "teq")):
            lo, est, hi = lo + P[0], est + P_EST, hi + P[1]
    if in_it and not taken: lo = 1               # condition may have failed: 1 cycle
    return lo, est, hi

def is_single_ls(mn):
    b = base(mn)
    if len(b) > 4 and b[-2:] in CONDS: b = b[:-2]
    return b.startswith(("ldr", "str")) and b not in ("ldrd", "strd") and not b.startswith(("ldm", "stm"))

if args.export_model:
    with open(args.export_model, 'wb') as model:
        model.write(struct.pack('<6I', 0x51424d31, WS, B, E, len(syms), len(insns)))
        for pc, (mn, ops, size) in sorted(insns.items()):
            costs = [v for taken in (False, True) for ls in (False, True)
                     for it in (False, True) for v in cost(mn, ops, taken, ls, it)]
            fields = [pc, size, bisect.bisect_right(starts, pc)-1,
                      int(is_single_ls(mn)), len(base(mn))-1 if base(mn).startswith('it') else 0,
                      int(sym(pc) == 'mark_begin'), *costs]
            model.write(struct.pack('<30I', *fields))
    sys.exit(0)

with open(out) as output:
    lines = [l.strip() for l in output if l.strip() and not l.startswith('#')]
if 'FAULT' in lines:
    parser.error('benchmark entered the fault handler')
names = [l.split() for l in lines]
pat = re.compile(r"\[[0-9a-f]+/([0-9a-f]+)/")
regions = []
cur, inbegin = None, False
pending = None                                   # (pc, region) awaiting next pc
prev_ls, it_left = False, 0
clock, buf = 0, {}                               # flash prefetch model state
unknown = collections.Counter()
for line in ([] if args.binary else open(log)):
    m = pat.search(line)
    if not m: continue
    pc = int(m.group(1), 16)
    if pending is not None:                      # settle the previous instruction's cost
        ppc, reg = pending
        mn, ops, size = insns.get(ppc, ("?", "", 2))
        if mn == "?": unknown[sym(ppc)] += 1
        in_it = it_left > 0
        lo, est, hi = cost(mn, ops, pc != ppc + size, prev_ls, in_it)
        stall = 0
        if WS:
            for line_ in sorted({ppc // LINE * LINE, (ppc + size - 1) // LINE * LINE}):
                if line_ in buf:
                    ready = buf[line_]
                    if ready > clock: stall += ready - clock; clock = ready
                    if line_ + LINE not in buf:          # moving into the prefetched line
                        buf = {line_: ready, line_ + LINE: max(ready, clock) + WS + 1}
                else:                                    # demand miss
                    stall += WS; clock += WS
                    buf = {line_: clock, line_ + LINE: clock + WS + 1}
        clock += lo
        if reg is not None: reg[1] += lo + stall; reg[2] += hi + stall; reg[4] += stall; reg[5] += est + stall
        prev_ls = is_single_ls(mn)
        if in_it: it_left -= 1
        if base(mn).startswith("it") and mn != "?": it_left = len(base(mn)) - 1
        pending = None
    if pc == B:
        cur, inbegin = None, True
        pending = (pc, None); continue
    if inbegin:
        if sym(pc) == "mark_begin": pending = (pc, None); continue
        inbegin = False
        cur = [0, 0, 0, collections.Counter(), 0, 0]   # insns, lo, hi, profile, stall, est
    if pc == E and cur is not None:
        regions.append(cur); cur = None
        pending = (pc, None); continue
    if cur is not None:
        cur[0] += 1; cur[3][sym(pc)] += 1
    pending = (pc, cur)

if args.binary:
    with open(args.binary, 'rb') as binary:
        header = binary.read(12)
        if header != struct.pack('<3I', 0x51424331, len(syms), 1):
            parser.error('incomplete or incompatible plugin result')
        width = (5+len(syms))*8
        while data := binary.read(width):
            if len(data) != width:
                parser.error('truncated plugin region')
            v = struct.unpack('<'+'Q'*(5+len(syms)), data)
            profile = collections.Counter()
            for (_, name), n in zip(syms, v[5:]):
                profile[name] += n
            regions.append([v[0], v[1], v[3], profile, v[4], v[2]])

if cur is not None or not regions or not names:
    parser.error('missing or incomplete marked benchmark regions')
if unknown:
    parser.error('trace contains PCs missing from disassembly: ' + str(dict(unknown)))
uniform = len(regions) // len(names)
expected = sum(int(p[1]) if len(p) > 1 else uniform for p in names)
if expected != len(regions):
    parser.error(f'expected {expected} regions, found {len(regions)}')
res, at = {}, 0
for parts in names:
    name = parts[0]; per = int(parts[1]) if len(parts) > 1 else uniform
    if per <= 0 or name in res:
        parser.error('region counts must be positive and group names unique')
    r = regions[at:at + per]; at += per
    p = collections.Counter()
    for q in r: p.update(q[3])
    n = [x[0] for x in r]; lo = [x[1] for x in r]; hi = [x[2] for x in r]
    res[name] = {"min": min(n), "max": max(n), "mean": sum(n) / len(n), "n": len(r),
                 "cycles": {"ws": WS, "min_lo": min(lo), "max_hi": max(hi),
                            "mean_lo": sum(lo) / len(r), "mean_hi": sum(hi) / len(r),
                            "mean_est": sum(x[5] for x in r) / len(r),
                            "mean_flash_stall": sum(x[4] for x in r) / len(r)},
                 "series": [[x[0], x[1], x[5], x[2]] for x in r],   # insns, lo, est, hi
                 "profile": dict(sorted(((k, v) for k, v in p.items() if v),
                                        key=lambda item: (-item[1], item[0]))[:12])}
if unknown:
    print("count.py: no disassembly for PCs in", dict(unknown), file=sys.stderr)
json.dump(res, sys.stdout, indent=1)
