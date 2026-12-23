"""
PEA assembler.

Syntax is close to the RP2040 PIO assembler:

    .program uart_tx
    .side_set 1 opt            ; side-set bit count, optional enable bit, [pindirs]
    .wrap_target
        pull       side 1 [7]
        set x, 7   side 0 [7]
    bitloop:
        out pins, 1
        jmp x-- bitloop [6]
    .wrap

Instruction word (32 bit, instruction memory is SRAM):
  [31:24] delay  [21] memory access  [20] line status select  [19:18] jump address [7:6]
  [17:15] opcode [14:10] side-set         [9:0] arguments
See docs/ISA.md.

Run as a script to print the hex words:  python -m pea.asm file.pea
"""
from __future__ import annotations

import re
import sys
from dataclasses import dataclass, field

OP = {"jmp": 0, "wait": 1, "in": 2, "out": 3, "pushpull": 4, "mov": 5, "irq": 6, "set": 7}

JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "pin": 6, "!osre": 7}
WAIT_SRC = {"gpio": 0, "pin": 1, "irq": 2, "jmppin": 3}
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "line": 4, "isr": 6, "osr": 7}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6, "line": 7}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 3, "pc": 5, "isr": 6, "osr": 7}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "line": 4, "status": 5, "isr": 6, "osr": 7}
SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4, "txcode": 5, "rxcode": 6}

# line-code engine status bits: "jmp <name> label", "wait 1 line <name>"
LINE_STAT = {"levent": 0, "lost": 1, "crcok": 2, "txbusy": 3, "rxon": 4, "rxbit": 5,
             "txfifo_empty": 6, "rxovf": 7}
# "line <command>"; the first two are queued in order with the transmitted bits
LINE_CMD = {"crcsend": 0x40, "crctx": 0x60, "crctx_b": 0x62,
            "crcrx": 0x01, "crcrx_b": 0x03, "clear": 0x04, "rxoff": 0x08, "txabort": 0x10}

IMEM_SIZE = 256             # shared by the two state machines of a pair
ADDR_MASK = 0xC003F         # jump target bits [7:6] and [5:0] in the word


def jump_bits(addr: int) -> int:
    return (addr & 0x3F) | (addr >> 6 & 3) << 18


def jump_addr(word: int) -> int:
    return (word & 0x3F) | (word >> 18 & 3) << 6


class AsmError(Exception):
    pass


@dataclass
class Program:
    name: str
    code: list = field(default_factory=list)        # 32-bit words, jump targets relative to 0
    jmp_fixups: list = field(default_factory=list)  # indices of JMP words to relocate
    labels: dict = field(default_factory=dict)
    wrap_target: int = 0
    wrap: int | None = None
    sideset_count: int = 0
    sideset_opt: bool = False
    sideset_pindirs: bool = False
    source_lines: list = field(default_factory=list)

    def __len__(self):
        return len(self.code)

    def relocated(self, origin: int) -> list:
        """Machine words with JMP targets moved to `origin`."""
        out = []
        for i, w in enumerate(self.code):
            if i in self.jmp_fixups:
                w = (w & ~ADDR_MASK) | jump_bits((jump_addr(w) + origin) & 0xFF)
            out.append(w)
        return out

    @property
    def wrap_top(self):
        return len(self.code) - 1 if self.wrap is None else self.wrap

    @property
    def sideset_cfg(self) -> int:
        return (self.sideset_count & 7) | (int(self.sideset_opt) << 3) | (int(self.sideset_pindirs) << 4)

    def hex(self, origin: int = 0) -> str:
        return "\n".join(f"{w:08x}" for w in self.relocated(origin))


def _num(tok: str, consts: dict) -> int:
    tok = tok.strip()
    if tok.lower() in consts:
        return consts[tok.lower()]
    try:
        return int(tok, 0)
    except ValueError:
        raise AsmError(f"bad number '{tok}'")


def assemble(text: str, defines: dict | None = None) -> dict[str, Program]:
    """Assemble one source file, which may hold several .program blocks."""
    progs: dict[str, Program] = {}
    cur: Program | None = None
    pending = []  # (prog, index, label, line)
    consts: dict[str, int] = {k.lower(): v for k, v in (defines or {}).items()}

    for lineno, raw in enumerate(text.splitlines(), 1):
        line = re.split(r"[;#]|//", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        try:
            if line.startswith("."):
                parts = line.split()
                d = parts[0].lower()
                if d == ".program":
                    cur = Program(parts[1])
                    progs[cur.name] = cur
                elif d == ".define":
                    consts.setdefault(parts[1].lower(), _num(parts[2], consts))
                elif cur is None:
                    raise AsmError("directive before .program")
                elif d == ".side_set":
                    cur.sideset_count = _num(parts[1], consts)
                    flags = [p.lower() for p in parts[2:]]
                    cur.sideset_opt = "opt" in flags
                    cur.sideset_pindirs = "pindirs" in flags
                    if cur.sideset_count + cur.sideset_opt > 5:
                        raise AsmError("side-set uses more than 5 bits")
                elif d == ".wrap_target":
                    cur.wrap_target = len(cur.code)
                elif d == ".wrap":
                    cur.wrap = len(cur.code) - 1
                else:
                    raise AsmError(f"unknown directive {d}")
                continue
            if cur is None:
                raise AsmError("instruction before .program")
            while True:
                m = re.match(r"^([A-Za-z_]\w*):\s*(.*)$", line)
                if not m:
                    break
                cur.labels[m.group(1)] = len(cur.code)
                line = m.group(2).strip()
            if not line:
                continue
            word, label = _encode(line, cur, consts)
            if label is not None:
                pending.append((cur, len(cur.code), label, lineno))
                cur.jmp_fixups.append(len(cur.code))
            cur.code.append(word)
            cur.source_lines.append(raw.strip())
        except AsmError as e:
            raise AsmError(f"line {lineno}: {e}: {raw.strip()}") from None

    for prog, idx, label, lineno in pending:
        if label in prog.labels:
            target = prog.labels[label]
        else:
            try:
                target = _num(label, consts)
            except AsmError:
                raise AsmError(f"line {lineno}: unknown label '{label}'") from None
        prog.code[idx] |= jump_bits(target)

    for p in progs.values():
        if len(p.code) > IMEM_SIZE:
            raise AsmError(f"program {p.name} too long ({len(p.code)} > {IMEM_SIZE})")
    return progs


def _delay(delay: int) -> int:
    if not 0 <= delay <= 255:
        raise AsmError("delay must be 0..255")
    return delay


def _side(prog: Program, side) -> int:
    if side is not None:
        if prog.sideset_count == 0:
            raise AsmError("side used but .side_set not declared")
        if not 0 <= side < (1 << prog.sideset_count):
            raise AsmError("side-set value too large")
        return side | ((1 << prog.sideset_count) if prog.sideset_opt else 0)
    if prog.sideset_count and not prog.sideset_opt:
        raise AsmError("side-set is mandatory (declare 'opt' to make it optional)")
    return 0


def _encode(line: str, prog: Program, consts: dict):
    # split off [delay] and side N
    delay = 0
    m = re.search(r"(?<!mem)\[\s*([^\]]+)\]\s*$", line)
    if m:
        delay = _num(m.group(1), consts)
        line = line[: m.start()].strip()
    side = None
    m = re.search(r"\bside(?:set)?\s+(\S+)\s*$", line, re.I)
    if m:
        side = _num(m.group(1), consts)
        line = line[: m.start()].strip()

    toks = line.replace(",", " ").split()
    mnem = toks[0].lower()
    args = [t.lower() for t in toks[1:]]
    label = None
    ext = 0

    if mnem == "nop":
        op, a = OP["mov"], (MOV_DST["y"] << 7) | MOV_SRC["y"]
    elif mnem == "jmp":
        op = OP["jmp"]
        cond = ""
        if len(args) == 2:
            cond = args[0]
        elif len(args) != 1:
            raise AsmError("jmp [cond] target")
        if cond in LINE_STAT:
            ext = 1 << 20
            a = LINE_STAT[cond] << 7
        elif cond in JMP_COND:
            a = JMP_COND[cond] << 7
        else:
            raise AsmError(f"bad jmp condition '{cond}'")
        label = toks[-1]
    elif mnem == "wait":
        op = OP["wait"]
        if len(args) != 3:
            raise AsmError("wait <pol> <gpio|pin|irq|jmppin> <index>")
        pol, src = _num(args[0], consts), args[1]
        if src == "line":
            if args[2] not in LINE_STAT:
                raise AsmError(f"bad line status '{args[2]}'")
            ext = 1 << 20
            a = ((pol & 1) << 9) | LINE_STAT[args[2]]
        elif src in WAIT_SRC:
            a = ((pol & 1) << 9) | (WAIT_SRC[src] << 7) | (_num(args[2], consts) & 0x1F)
        else:
            raise AsmError(f"bad wait source '{src}'")
    elif mnem in ("in", "out"):
        table = IN_SRC if mnem == "in" else OUT_DST
        if len(args) != 2 or args[0] not in table:
            raise AsmError(f"{mnem} <{'|'.join(table)}>, <1..32>")
        n = _num(args[1], consts)
        if not 1 <= n <= 32:
            raise AsmError("bit count must be 1..32")
        if mnem == "in" and args[0] == "line" and n > 8:
            raise AsmError("in line takes at most 8 bits")
        op = OP[mnem]
        a = (table[args[0]] << 7) | (n & 0x1F)
    elif mnem in ("push", "pull"):
        op = OP["pushpull"]
        block = 1
        cond = 0
        for t in args:
            if t in ("iffull", "ifempty"):
                cond = 1
            elif t == "block":
                block = 1
            elif t == "noblock":
                block = 0
            else:
                raise AsmError(f"bad {mnem} option '{t}'")
        a = ((mnem == "pull") << 9) | (cond << 8) | (block << 7)
    elif mnem == "mov":
        if len(args) != 2:
            raise AsmError("mov <dst>, [!|~|::]<src>")
        dst, src = args
        mem = {"mem[y]": 0, "mem[y++]": 2}
        if src in mem and dst == "osr":                  # load
            ext, op, a = 1 << 21, OP["mov"], mem[src]
            return (_delay(delay) << 24) | ext | (op << 15) | _side(prog, side) << 10 | a, None
        if dst in mem and src == "isr":                  # store
            ext, op, a = 1 << 21, OP["mov"], mem[dst] | 1
            return (_delay(delay) << 24) | ext | (op << 15) | _side(prog, side) << 10 | a, None
        mop = 0
        if src.startswith(("!", "~")):
            mop, src = 1, src[1:]
        elif src.startswith("::"):
            mop, src = 2, src[2:]
        if dst not in MOV_DST or src not in MOV_SRC:
            raise AsmError("bad mov operand")
        op = OP["mov"]
        a = (MOV_DST[dst] << 7) | (mop << 5) | MOV_SRC[src]
    elif mnem == "irq":
        op = OP["irq"]
        clr = wait = 0
        rest = []
        for t in args:
            if t in ("set", "nowait"):
                pass
            elif t == "wait":
                wait = 1
            elif t == "clear":
                clr = 1
            else:
                rest.append(t)
        if len(rest) != 1:
            raise AsmError("irq [set|wait|clear] <0..7>")
        a = (clr << 6) | (wait << 5) | (_num(rest[0], consts) & 7)
    elif mnem == "set":
        if len(args) != 2 or args[0] not in SET_DST:
            raise AsmError("set <pins|x|y|pindirs|txcode|rxcode>, <0..127>")
        v = _num(args[1], consts)
        if not 0 <= v <= 127:
            raise AsmError("set value must be 0..127")
        op = OP["set"]
        a = (SET_DST[args[0]] << 7) | v
    elif mnem == "line":
        if len(args) != 1 or args[0] not in LINE_CMD:
            raise AsmError(f"line <{'|'.join(LINE_CMD)}>")
        op = OP["set"]
        a = (7 << 7) | LINE_CMD[args[0]]
    else:
        raise AsmError(f"unknown instruction '{mnem}'")

    return (_delay(delay) << 24) | ext | (op << 15) | (_side(prog, side) << 10) | (a & 0x3FF), label


def assemble_file(path: str, defines: dict | None = None) -> dict[str, Program]:
    with open(path) as f:
        return assemble(f.read(), defines)


if __name__ == "__main__":
    for path in sys.argv[1:]:
        for p in assemble_file(path).values():
            print(f"; {p.name}: {len(p)} words, wrap {p.wrap_target}..{p.wrap_top}, "
                  f"side_set {p.sideset_count}{' opt' if p.sideset_opt else ''}"
                  f"{' pindirs' if p.sideset_pindirs else ''}")
            for i, (w, s) in enumerate(zip(p.code, p.source_lines)):
                print(f"{i:2d}: {w:08x}   {s}")
