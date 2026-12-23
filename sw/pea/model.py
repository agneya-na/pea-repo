"""
Reference model of the PEA state machines, written from docs/ISA.md.

`Chip.clock()` advances one system clock. Instructions act at the tick; the
only thing the model takes from the implementation is the slot rule: a tick in
the sibling's slot reaches FIFOs and IRQ flags one clock later. Pin values are
exact either way. The line-code engine is not modelled (it has its own tests).
"""
from __future__ import annotations

M32 = 0xFFFFFFFF
PIN_LATENCY = 3             # clocks from tick to the output latch input


def rol(v, n):
    n &= 31
    return ((v << n) | (v >> (32 - n))) & M32 if n else v & M32


def rev(v):
    return int(f"{v & M32:032b}"[::-1], 2)


class SM:
    def __init__(self, chip, index, cfg, imem):
        self.chip, self.i, self.c, self.imem = chip, index, cfg, imem
        self.pc = cfg["start"]
        self.x = self.y = self.isr = self.osr = 0
        self.isr_n, self.osr_n = 0, 32
        self.delay = 0
        self.irq_waiting = False
        self.skip = False       # second tick of a memory access
        self.tx, self.rx = [], []
        self.div, self.acc = 0, 0

    # one tick; `pins` as they were at the tick
    def execute(self, pins):
        if self.skip:
            self.skip = False
            return
        if self.delay:
            self.delay -= 1
            return
        c, chip = self.c, self.chip
        w = self.imem[self.pc]
        op, a, side = w >> 15 & 7, w & 0x3FF, w >> 10 & 31
        a_hi, a_lo = a >> 7, a & 0x7F
        thr = lambda t: t or 32
        nbits = (a & 31) or 32
        mask = (1 << nbits) - 1
        status = chip.line_stat & ~0x40 | int(not self.tx) << 6
        writes, target, stall = [], None, False
        osr_empty = self.osr_n >= thr(c["pull_thresh"])
        inpins = rol(pins, 32 - c["in_base"])

        def wr(direction, value, base, count):
            for k in range(min(count, 32)):
                writes.append((direction, (base + k) & 31, value >> k & 1))

        def put(dst, v, table):
            nonlocal target
            what = table.get(dst)
            if what == "pins":
                wr(0, v, c["out_base"], c["out_count"])
            elif what == "pindirs":
                wr(1, v, c["out_base"], c["out_count"])
            elif what == "x":
                self.x = v
            elif what == "y":
                self.y = v
            elif what == "pc":
                target = v & 0xFF

        if op == 0:                                                     # JMP
            if w >> 20 & 1:
                take = bool(status >> a_hi & 1)
            else:
                take = [True, self.x == 0, self.x != 0, self.y == 0, self.y != 0,
                        self.x != self.y, bool(pins >> c["jmp_pin"] & 1), not osr_empty][a_hi]
                if a_hi == 2:
                    self.x = (self.x - 1) & M32
                if a_hi == 4:
                    self.y = (self.y - 1) & M32
            if take:
                target = (w >> 18 & 3) << 6 | (a & 0x3F)
        elif op == 1:                                                   # WAIT
            pol, src, idx = a >> 9, a >> 7 & 3, a & 31
            if w >> 20 & 1:
                v = status >> (idx & 7) & 1
            else:
                v = [pins >> idx, inpins >> idx, chip.irq >> (idx & 7), pins >> c["jmp_pin"]][src] & 1
            stall = v != pol
            if not stall and not w >> 20 & 1 and src == 2 and pol:
                chip.irq_clr |= 1 << (idx & 7)
        elif op == 2:                                                   # IN
            v = [inpins, self.x, self.y, 0, 0, 0, self.isr, self.osr][a_hi] & mask
            new = (self.isr >> nbits | v << (32 - nbits)) if c["in_right"] else (self.isr << nbits | v)
            new &= M32
            n = self.isr_n + nbits
            if c["autopush"] and n >= thr(c["push_thresh"]):
                if len(self.rx) >= 4:
                    stall = True
                else:
                    chip.fifo_ops.append((self.rx, "push", new))
                    self.isr, self.isr_n = 0, 0
            else:
                self.isr, self.isr_n = new, min(n, 32)
        elif op == 3:                                                   # OUT
            refill = c["autopull"] and osr_empty
            if refill and not self.tx:
                stall = True
            else:
                src, n = (self.tx[0], 0) if refill else (self.osr, self.osr_n)
                if refill:
                    chip.fifo_ops.append((self.tx, "pop", None))
                if c["out_right"]:
                    v, self.osr = src & mask, src >> nbits
                else:
                    v, self.osr = src >> (32 - nbits), src << nbits & M32
                self.osr_n = min(n + nbits, 32)
                if a_hi == 6:
                    self.isr, self.isr_n = v, nbits
                put(a_hi, v, {0: "pins", 1: "x", 2: "y", 4: "pindirs", 5: "pc"})
        elif op == 4:
            cond, block = a >> 8 & 1, a >> 7 & 1
            if not a >> 9:                                              # PUSH
                if not (cond and self.isr_n < thr(c["push_thresh"])):
                    if len(self.rx) >= 4 and block:
                        stall = True
                    else:
                        if len(self.rx) < 4:
                            chip.fifo_ops.append((self.rx, "push", self.isr))
                        self.isr, self.isr_n = 0, 0
            elif not (cond and not osr_empty):                          # PULL
                if not self.tx:
                    if block:
                        stall = True
                    else:
                        self.osr, self.osr_n = self.x, 0
                else:
                    self.osr, self.osr_n = self.tx[0], 0
                    chip.fifo_ops.append((self.tx, "pop", None))
        elif op == 5 and w >> 21 & 1:                                   # memory access
            addr = self.y & 0xFF
            if a & 2:
                self.y = self.y & ~0xFF | (addr + 1) & 0xFF
            if a & 1:
                self.imem[addr] = self.isr
                chip.stores.append((self.i >> 1, addr))
                self.isr, self.isr_n = 0, 0
            else:
                self.osr, self.osr_n = self.imem[addr], 0
            self.skip = True
        elif op == 5:                                                   # MOV
            v = [inpins, self.x, self.y, 0, status, 0 if self.tx else M32,
                 self.isr, self.osr][a & 7]
            v = {1: ~v & M32, 2: rev(v)}.get(a >> 5 & 3, v)
            if a_hi == 6:
                self.isr, self.isr_n = v, 0
            elif a_hi == 7:
                self.osr, self.osr_n = v, 0
            else:
                put(a_hi, v, {0: "pins", 1: "x", 2: "y", 3: "pindirs", 5: "pc"})
        elif op == 6:                                                   # IRQ
            bit = 1 << (a & 7)
            if a >> 6 & 1:
                chip.irq_clr |= bit
            elif not a >> 5 & 1:
                chip.irq_set |= bit
            elif not self.irq_waiting:
                chip.irq_set |= bit
                self.irq_waiting = stall = True
            elif chip.irq & bit:
                stall = True
            else:
                self.irq_waiting = False
        else:                                                           # SET
            if a_hi in (0, 4):
                wr(a_hi >> 2, a_lo, c["set_base"], c["set_count"])
            elif a_hi == 1:
                self.x = a_lo
            elif a_hi == 2:
                self.y = a_lo

        if stall:
            writes = []
        n = c["ss_count"]
        if n and (not c["ss_opt"] or side >> n & 1):
            wr(int(c["ss_pindirs"]), side, c["ss_base"], n)             # wins over the instruction
        chip.pin_queue.append((chip.tick_time + PIN_LATENCY, self.i, writes))
        if not stall:
            self.delay = w >> 24
            self.pc = target if target is not None else (
                c["wrap_bottom"] if self.pc == c["wrap_top"] else (self.pc + 1) & 0xFF)


class Chip:
    def __init__(self, cfgs, imems, slot):
        """cfgs: one dict per SM (None = disabled); imems: two word lists;
        slot: which SM of each pair executes in the first clock."""
        self.t, self.slot, self.irq = 0, slot, 0
        self.out, self.oe = 0, 0
        self.pins_prev = 0
        self.line_stat = 0      # status of the line-code engine, set by the caller
        self.pin_queue = []
        self.stores = []        # (bank, address) of every program store
        self.sms = [SM(self, i, c, imems[i >> 1]) if c else None for i, c in enumerate(cfgs)]
        self.late = [False] * 4

    def clock(self, ui, uio):
        """ui, uio: synchronised inputs during this clock. Returns the output
        latches {oe, out} as they are after the clock edge."""
        pins = uio | (self.out >> 8 & 0xFF) << 8 | ui << 16
        self.irq_set = self.irq_clr = 0
        self.fifo_ops = []
        for sm in self.sms:
            if sm is None:
                continue
            tick = sm.div == 0
            mine = (sm.i & 1) == self.slot
            if mine and self.late[sm.i]:
                self.tick_time = self.t - 1
                sm.execute(self.pins_prev)
            elif mine and tick:
                self.tick_time = self.t
                sm.execute(pins)
            self.late[sm.i] = tick and not mine
            if tick:
                sm.acc += sm.c["div_frac"]
                sm.div = max(sm.c["div_int"], 2) - 1 + (sm.acc >> 8)
                sm.acc &= 0xFF
            else:
                sm.div -= 1
        for fifo, what, v in self.fifo_ops:
            fifo.append(v) if what == "push" else fifo.pop(0)
        self.irq = (self.irq | self.irq_set) & ~self.irq_clr
        due = sorted((e for e in self.pin_queue if e[0] == self.t), key=lambda e: e[1])
        self.pin_queue = [e for e in self.pin_queue if e[0] > self.t]
        for _, _, writes in due:
            for direction, pin, v in writes:
                if direction == 0 and pin < 16:
                    self.out = self.out & ~(1 << pin) | v << pin
                elif direction == 1 and pin < 8:
                    self.oe = self.oe & ~(1 << pin) | v << pin
        self.pins_prev = pins
        self.t += 1
        self.slot ^= 1
        return self.oe, self.out
