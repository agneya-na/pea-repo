"""
Line-code compiler for the PEA line-code engine.

A line code is written as a Python step function

    step(state, bit) -> (next_state, symbols, consume, flag)

where `state` is any hashable value, `symbols` is a tuple of output bits,
consume=0 means "insert these symbols and look at the same bit again" (bit
stuffing, or the sync pattern an entry state begins with; what is inserted must
not depend on the bit), and flag=1 marks an end of frame or a code violation. The compiler
explores the reachable states, splits outputs longer than 4 symbols, merges
equivalent states and packs the result into the engine's table.

`prove` then checks that a decoder undoes an encoder for every possible bit
sequence of any length: it walks the whole reachable product of encoder state,
decoder state and bits in flight, which is finite. That is a proof about the
pair, not about a standard: agreement with a standard is tested separately
against independent decoders (test/test_line.py).

    python -m pea.linecode        # table sizes and proofs for the library
"""
from __future__ import annotations

from collections import deque

MAX_OUT = 4
STATES = 128


def enc(nxt, *syms):
    """Encoder step that uses the bit."""
    return nxt, syms, 1, 0


def stuff(nxt, *syms):
    """Encoder step that inserts symbols and does not use the bit."""
    return nxt, syms, 0, 0


def dec(nxt, *bits, end=False):
    """Decoder step."""
    return nxt, bits, 1, int(end)


class Machine:
    def __init__(self, step, entries: dict):
        self.rows, self.entries = self._minimise(*self._explore(step, entries))

    def __len__(self):
        return len(self.rows)

    @staticmethod
    def _explore(step, entries):
        table, todo = {}, list(entries.values())
        while todo:
            s = todo.pop()
            if s in table:
                continue
            row = []
            for bit in (0, 1):
                if isinstance(s, tuple) and s and s[0] == "#rest":
                    n, o, c, f = s[2], s[1], 0, 0
                else:
                    n, o, c, f = step(s, bit)
                if len(o) > MAX_OUT:
                    n, o = ("#rest", tuple(o[MAX_OUT:]), n), o[:MAX_OUT]
                row.append((n, tuple(o), c, f))
                todo.append(n)
            if row[0][2] == 0 and row[0] != row[1]:
                raise ValueError(f"state {s!r}: inserted symbols depend on the next bit")
            table[s] = row
            if len(table) > 5000:
                raise ValueError("line code has too many states")
        return table, entries

    @staticmethod
    def _minimise(table, entries):
        cls = {s: 0 for s in table}
        while True:
            sig = {s: tuple((cls[n], o, c, f) for n, o, c, f in table[s]) for s in table}
            ids: dict = {}
            new = {s: ids.setdefault(sig[s], len(ids)) for s in table}
            if len(ids) == len(set(cls.values())):
                break
            cls = new
        order: dict = {}
        for s in entries.values():
            order.setdefault(new[s], len(order))
        for s in table:
            order.setdefault(new[s], len(order))
        rows = [None] * len(order)
        for s in table:
            rows[order[new[s]]] = [(order[new[n]], o, c, f) for n, o, c, f in table[s]]
        return rows, {k: order[new[s]] for k, s in entries.items()}


def prove(e: Machine, d: Machine, e_entry: str, d_entry: str, prefix=(), before=(), limit=500_000):
    """True result: for every bit sequence, the decoder returns exactly the
    encoder's input. `prefix` bits (a sync pattern) are sent first and must be
    swallowed by the decoder; `before` are line symbols that precede the
    encoder's output (an opening flag). Returns (ok, reachable states, reason)."""
    def feed(ds, flight, syms):
        for y in syms:
            while True:
                ds, o, c, f = d.rows[ds][y]
                if f:
                    return None, None, "decoder flags an error"
                for b in o:
                    if not flight or flight[0] != b:
                        return None, None, "wrong bit"
                    flight = flight[1:]
                if c:
                    break
        return ds, flight, ""

    es, (ds, _, why) = e.entries[e_entry], feed(d.entries[d_entry], (), before)
    if why:
        return False, 0, why + " before the data"
    for b in prefix:
        while True:
            es, o, c, _ = e.rows[es][b]
            ds, _, why = feed(ds, (), o)
            if why:
                return False, 0, why + " in the prefix"
            if c:
                break
    seen, todo = set(), deque([(es, ds, ())])
    while todo:
        st = todo.popleft()
        if st in seen:
            continue
        seen.add(st)
        if len(seen) > limit:
            return False, len(seen), "not bounded"
        es, ds, flight = st
        for b in (0, 1):
            n, o, c, _ = e.rows[es][b]
            ds2, fl, why = feed(ds, flight + (b,) if c else flight, o)
            if why:
                return False, len(seen), why
            if len(fl) > 40:
                return False, len(seen), "data stuck in the decoder"
            todo.append((n, ds2, fl))
    return True, len(seen), "ok"


class LineTable:
    """The 128-state table memory: several machines side by side.
    `names` maps entry names to state numbers, for `set txcode/rxcode` (pass
    it as `defines` to the assembler)."""

    def __init__(self):
        self.words: list[int] = []
        self.names: dict[str, int] = {}

    def add(self, machine: Machine, **names):
        """names: assembler constant -> entry name of the machine."""
        base = len(self.words) // 2
        if base + len(machine) > STATES:
            raise MemoryError(f"line table full: {base} + {len(machine)} states")
        for row in machine.rows:
            for n, o, c, f in row:
                bits = sum(b << i for i, b in enumerate(o))
                self.words.append((base + n) | bits << 7 | len(o) << 11 | c << 14 | f << 15)
        for const, entry in names.items():
            self.names[const] = base + machine.entries[entry]
        return self


# ---------------------------------------------------------------------------
# library
# ---------------------------------------------------------------------------
RAW = Machine(lambda s, b: enc(0, b), {"start": 0})
RAW_RX = Machine(lambda s, y: dec(0, y), {"start": 0})


# --- USB low / full speed: NRZI, a 0 stuffed after six 1s. Line level 1 = J.
def _usb_tx(s, b):
    if s == "packet":                    # SYNC: KJKJKJKK, ends in level 0 after one 1
        return stuff((0, 1), 0, 1, 0, 1, 0, 1, 0, 0)
    lvl, ones = s
    if ones == 6:
        return stuff((lvl ^ 1, 0), lvl ^ 1)
    return enc((lvl, ones + 1), lvl) if b else enc((lvl ^ 1, 0), lvl ^ 1)


def _usb_rx(s, y):
    if s[0] == "hunt":                   # SYNC is seven 0s and a 1; accept from three 0s
        _, lvl, zeros = s
        if y != lvl:
            return dec(("hunt", y, min(zeros + 1, 3)))
        return dec((y, 1)) if zeros == 3 else dec(("hunt", y, 0))
    lvl, ones = s
    b = int(y == lvl)
    if ones == 6:
        return dec((y, 0), end=b)        # a seventh 1: bit-stuff error
    return dec((y, ones + 1 if b else 0), b)


USB_TX = Machine(_usb_tx, {"start": (1, 0), "packet": "packet"})
USB_RX = Machine(_usb_rx, {"start": ("hunt", 1, 0)})
USB_SYNC = (0, 0, 0, 0, 0, 0, 0, 1)


# --- CAN 2.0: after five equal bits, one of the opposite value
def _can_tx(s, b):
    lvl, run = s
    if run == 5:
        return stuff((lvl ^ 1, 1), lvl ^ 1)
    return enc((b, run + 1 if b == lvl else 1), b)


def _can_rx(s, y):
    lvl, run = s
    if run == 5:                         # six equal bits: end of frame or error frame
        return dec((y, 1), end=y == lvl)
    return dec((y, run + 1 if y == lvl else 1), y)


CAN_TX = Machine(_can_tx, {"start": (1, 0)})
CAN_RX = Machine(_can_rx, {"start": (1, 0)})


# --- HDLC, NRZI optional: a 0 stuffed after five 1s, frames between 01111110 flags
def _hdlc_tx(ones, b):
    if ones == "flag":
        return stuff(0, 0, 1, 1, 1, 1, 1, 1, 0)
    if ones == 5:
        return stuff(0, 0)
    return enc(ones + 1 if b else 0, b)


HDLC_TX = Machine(_hdlc_tx, {"start": 0, "flag": "flag"})


def _hdlc_rx(s, y):
    """Finds the flags as well. A 0 and the 1s after it are held back until it
    is clear that they are data and not the start of a closing flag.
    fresh: nothing delivered since the opening flag."""
    if s[0] == "hunt":
        ones = s[1]
        if y:
            return dec(("hunt", min(ones + 1, 7)))
        return dec(("data", 0, 0, True)) if ones == 6 else dec(("hunt", 0))
    _, zero, ones, fresh = s
    held = [0] * zero + [1] * ones
    if y:                                # seven 1s: the sender aborted
        return dec(("hunt", 7), end=1) if ones == 6 else dec(("data", zero, ones + 1, fresh))
    if ones == 6:                        # flag
        return dec(("data", 0, 0, True), end=not fresh)
    if ones == 5:                        # stuffed 0: drop it
        return dec(("data", 0, 0, False), *held)
    return dec(("data", 1, 0, fresh and not held), *held)


HDLC_RX = Machine(_hdlc_rx, {"start": ("hunt", 0)})
HDLC_FLAG = (0, 1, 1, 1, 1, 1, 1, 0)


# --- Manchester as in 10BASE-T (0 = high-low), and biphase mark
MANCHESTER_TX = Machine(lambda s, b: enc(0, b ^ 1, b), {"start": 0})


def _manchester_rx(s, y):
    if s is None:
        return dec(y)                    # first half
    return dec(None, y, end=y == s)      # second half must differ


MANCHESTER_RX = Machine(_manchester_rx, {"start": None})

# End of an Ethernet frame: positive for 3 bit times, right after the last bit
TP_IDL_TX = Machine(lambda s, b: enc(1, 1) if s else stuff(1, 1, 1, 1, 1, 1, 1), {"start": 0})

BIPHASE_TX = Machine(lambda l, b: enc(l ^ 1 ^ b, l ^ 1, l ^ 1 ^ b), {"start": 0})


def _biphase_rx(s, y):
    if s[0] == "a":
        return dec(("b", y), end=y == s[1])
    return dec(("a", y), int(y != s[1]))


BIPHASE_RX = Machine(_biphase_rx, {"start": ("a", 0)})

# --- pulse-width and pulse-distance codes: one bit is several time slots
WS2812_TX = Machine(lambda s, b: enc(0, 1, b, 0), {"start": 0})
NEC_IR_TX = Machine(lambda s, b: enc(0, 1, 0, 0, 0) if b else enc(0, 1, 0), {"start": 0})


def _nec_rx(s, y):
    if s == 0:
        return dec(1) if y else dec(0, end=1)
    if s in (1, 3):
        return dec(s + 1, end=y)
    if s == 2:
        return dec(1, 0) if y else dec(3)
    return dec(1, 1) if y else dec(4, end=1)


NEC_IR_RX = Machine(_nec_rx, {"start": 0})

# --- 4B5B data symbols (FDDI, 100BASE-X), most significant bit first
_4B5B = [0b11110, 0b01001, 0b10100, 0b10101, 0b01010, 0b01011, 0b01110, 0b01111,
         0b10010, 0b10011, 0b10110, 0b10111, 0b11010, 0b11011, 0b11100, 0b11101]


def _4b5b_tx(s, b):
    s = s + (b,)
    if len(s) < 4:
        return enc(s)
    v = _4B5B[int("".join(map(str, s)), 2)]
    return enc((), *[v >> i & 1 for i in (4, 3, 2, 1, 0)])


def _4b5b_rx(s, y):
    s = s + (y,)
    if len(s) < 5:
        return dec(s)
    v = int("".join(map(str, s)), 2)
    if v not in _4B5B:
        return dec((), end=1)
    v = _4B5B.index(v)
    return dec((), *[v >> i & 1 for i in (3, 2, 1, 0)])


X4B5B_TX = Machine(_4b5b_tx, {"start": ()})
X4B5B_RX = Machine(_4b5b_rx, {"start": ()})

# --- MFM (floppy disks): a clock pulse only between two 0s
MFM_TX = Machine(lambda p, b: enc(b, 0, 1) if b else enc(b, p ^ 1, 0), {"start": 0})
MFM_RX = Machine(lambda s, y: dec(0, y) if s else dec(1), {"start": 0})

LIBRARY = {      # encoder, decoder, decoder entry, prefix bits, symbols sent before
    "USB (NRZI, stuff after six 1s)": (USB_TX, USB_RX, "start", USB_SYNC, ()),
    "CAN (stuff after five equal)": (CAN_TX, CAN_RX, "start", (), ()),
    "HDLC (stuff after five 1s, flags)": (HDLC_TX, HDLC_RX, "start", (), HDLC_FLAG),
    "Manchester (10BASE-T)": (MANCHESTER_TX, MANCHESTER_RX, "start", (), ()),
    "Biphase mark (S/PDIF, USB-PD)": (BIPHASE_TX, BIPHASE_RX, "start", (), ()),
    "MFM (floppy disk)": (MFM_TX, MFM_RX, "start", (), ()),
    "4B5B (FDDI, 100BASE-X)": (X4B5B_TX, X4B5B_RX, "start", (), ()),
    "NEC infrared (pulse distance)": (NEC_IR_TX, NEC_IR_RX, "start", (), ()),
}


def standard_table() -> LineTable:
    """All codes the programs in sw/programs use, loaded together (111 of 128
    states), so protocols can change without reloading the table."""
    return (LineTable()
            .add(RAW, RAW="start")
            .add(USB_TX, USB_PACKET="packet").add(USB_RX, USB_RX="start")
            .add(CAN_TX, CAN_TX="start").add(CAN_RX, CAN_RX="start")
            .add(HDLC_TX, HDLC_FLAG="flag").add(HDLC_RX, HDLC_RX="start")
            .add(WS2812_TX, WS2812_TX="start")
            .add(MANCHESTER_TX, MANCH_TX="start").add(TP_IDL_TX, TP_IDL="start"))


def report(library=None):
    ok_all = True
    print(f"{'line code':34s} {'enc':>4s} {'dec':>4s}  result")
    for name, (e, d, entry, prefix, before) in (library or LIBRARY).items():
        ok, n, why = prove(e, d, "start", entry, prefix, before)
        ok_all &= ok
        print(f"{name:34s} {len(e):4d} {len(d):4d}  "
              + (f"proved ({n} product states)" if ok else f"FAILED: {why}"))
    return ok_all


if __name__ == "__main__":
    raise SystemExit(0 if report() else 1)
