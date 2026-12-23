from __future__ import annotations

CMD_WRITE = 0x02
CMD_READ = 0x03

# global registers
R_ID = 0x00
R_VERSION = 0x01
R_CTRL = 0x02
R_RESTART = 0x03
R_IRQ = 0x04
R_IRQ_FORCE = 0x05
R_FIFO_STAT = 0x06
R_FIFO_STAT2 = 0x07
R_IMEM_ADDR = 0x08
R_IMEM_DATA = 0x09
R_PIN_SET_LO = 0x0A
R_PIN_CLR_LO = 0x0B
R_PIN_SET_HI = 0x0C
R_PIN_CLR_HI = 0x0D
R_OE_SET = 0x0E
R_OE_CLR = 0x0F
R_FIFO0 = 0x10
R_IMEM_BANK = 0x14          # 0: SM0 and SM1, 1: SM2 and SM3
# line-code engine
R_LT_ADDR = 0x15
R_LT_DATA = 0x16
R_LDIV_L = 0x17
R_LINE_CRC = 0x1E
R_LINE_STAT = 0x1F

# per state machine registers (offset from sm_base(n))
CLKDIV_INT_L = 0x00
CLKDIV_INT_H = 0x01
CLKDIV_FRAC = 0x02
WRAP_TOP = 0x03
WRAP_BOTTOM = 0x04
START_PC = 0x05
JMP_PIN = 0x06
OUT_BASE = 0x07
OUT_COUNT = 0x08
SET_BASE = 0x09
SET_COUNT = 0x0A
IN_BASE = 0x0B
SIDESET_BASE = 0x0C
SIDESET_CFG = 0x0D
SHIFT_CFG = 0x0E
PULL_THRESH = 0x0F
PUSH_THRESH = 0x10
FIFO_LEVEL = 0x11
PC = 0x12
CHAIN_CFG = 0x13

# pin numbers as seen by the state machines
def UIO(n): return n            # bidirectional pins
def UO(n): return 8 + n         # output pins (uo[7] is reserved for MISO)
def UI(n): return 16 + n        # input pins (ui[5..7] are the host SPI)


def sm_base(sm: int) -> int:
    return 0x20 * (sm + 1)


def wr(addr: int, data) -> list:
    return [CMD_WRITE, addr & 0xFF] + [d & 0xFF for d in data]


def rd(addr: int, n: int = 1) -> list:
    return [CMD_READ, addr & 0xFF] + [0] * n


def load_program_frames(words, origin: int, sm: int = 0) -> list:
    """Load machine words for state machine `sm` (its sibling sees them too):
    select the bank, set the address, stream 4 bytes per instruction."""
    data = []
    for w in words:
        data += [w >> s & 0xFF for s in (0, 8, 16, 24)]
    return [wr(R_IMEM_BANK, [sm >> 1]), wr(R_IMEM_ADDR, [origin]), wr(R_IMEM_DATA, data)]


def load_data_frames(data, origin: int, sm: int = 0) -> list:
    """Bytes for `mov osr, mem[y]`, 4 to a word, LSB first."""
    data = bytes(data) + bytes(-len(data) % 4)
    return [wr(R_IMEM_BANK, [sm >> 1]), wr(R_IMEM_ADDR, [origin]), wr(R_IMEM_DATA, data)]


def read_memory_frames(origin: int, nbytes: int, sm: int = 0) -> list:
    """The last frame returns the data."""
    return [wr(R_IMEM_BANK, [sm >> 1]), wr(R_IMEM_ADDR, [origin]), rd(R_IMEM_DATA, nbytes)]


ETH_PREAMBLE = bytes([0x55] * 7 + [0xD5])


def line_table_frames(words, base: int = 0) -> list:
    """Load line-code table entries (linecode.LineTable.words)."""
    data = []
    for w in words:
        data += [w & 0xFF, w >> 8]
    return [wr(R_LT_ADDR, [base]), wr(R_LT_DATA, data)]


def bitrev(v: int, width: int) -> int:
    return int(f"{v & ((1 << width) - 1):0{width}b}"[::-1], 2)


class Crc:
    """One CRC setting. `poly` is the usual (MSB-first) polynomial without its
    top bit. `lsb_first`: how the protocol sends the CRC-covered data bits."""

    def __init__(self, width, poly, ones=True, invert=True):
        self.width, self.ones, self.invert = width, ones, invert
        # The engine shifts right with the first-sent bit in bit 0, so the
        # constant is the bit-reversed polynomial for any bit order.
        self.rpoly = bitrev(poly, width)

    def step(self, state, bit):
        return (state >> 1) ^ (self.rpoly if (state ^ bit) & 1 else 0)

    def run(self, bits):
        s = (1 << self.width) - 1 if self.ones else 0
        for b in bits:
            s = self.step(s, b)
        return s

    def crc_bits(self, bits):
        """The CRC as sent on the wire, first bit first."""
        s = self.run(bits) ^ ((1 << self.width) - 1 if self.invert else 0)
        return [s >> i & 1 for i in range(self.width)]

    @property
    def magic(self):
        """State after any good frame including its CRC."""
        return self.run(self.crc_bits([]))

    @property
    def flags(self):
        return self.width | int(self.ones) << 6 | int(self.invert) << 7


def crc_config(crc: "Crc | None" = None, crc_b: "Crc | None" = None) -> list:
    """The 12 bytes of the CRC port: bank A (up to 32 bits), bank B (up to 8)."""
    a, b = crc or Crc(1, 1), crc_b or Crc(1, 1)
    le = lambda v: [v >> s & 0xFF for s in (0, 8, 16, 24)]
    return le(a.rpoly) + le(a.magic) + [a.flags, b.rpoly, b.magic, b.flags]


CRCS = {"usb": (Crc(16, 0x8005), Crc(5, 0x05)), "can": (Crc(15, 0x4599, ones=False, invert=False), None),
        "hdlc": (Crc(16, 0x1021), None), "ethernet": (Crc(32, 0x04C11DB7), None)}


def line_config_frames(*, clkdiv=(2, 0), tx_pin=15, tx_diff=False, tx_od=False, rx_pin=15,
                       rx_pair=False, rx_resync=True, tx_sm=0, rx_sm=0, arbitrate=False,
                       crc: "Crc | None" = None, crc_b: "Crc | None" = None) -> list:
    """Configure the line-code engine. clkdiv is per symbol (table output)."""
    regs = [clkdiv[0] & 0xFF, clkdiv[0] >> 8, clkdiv[1],
            tx_pin | int(tx_diff) << 5 | int(tx_od) << 6,
            rx_pin | int(rx_pair) << 5 | int(rx_resync) << 6,
            tx_sm | rx_sm << 2 | int(arbitrate) << 4]
    return [wr(R_LDIV_L, regs), wr(R_LINE_CRC, crc_config(crc, crc_b))]


def clkdiv_from(sys_hz: float, tick_hz: float):
    div = sys_hz / tick_hz
    if div < 2:
        raise ValueError("tick rate above system clock / 2 (one instruction every 2 clocks at most)")
    i = int(div)
    f = int(round((div - i) * 256))
    if f == 256:
        i, f = i + 1, 0
    if i > 0xFFFF:
        raise ValueError("divider too large")
    return i, f


def sm_config_frames(sm: int, prog, origin: int, *, clkdiv=(1, 0),
                     out_base=0, out_count=0, set_base=0, set_count=0,
                     in_base=0, sideset_base=0, jmp_pin=0,
                     out_right=True, in_right=True, autopull=False, autopush=False,
                     pull_thresh=32, push_thresh=32, fifo_bytes=1,
                     tx_msb_align=False, rx_msb_align=False, chain=False,
                     entry: str | None = None) -> list:
    """Register writes that configure state machine `sm` for program `prog`
    loaded at `origin`. One burst write (addresses auto-increment)."""
    start = origin + (prog.labels[entry] if entry else 0)
    shift = (int(out_right) | int(in_right) << 1 | int(autopull) << 2 | int(autopush) << 3
             | ((fifo_bytes - 1) & 3) << 4 | int(tx_msb_align) << 6 | int(rx_msb_align) << 7)
    regs = [
        clkdiv[0] & 0xFF, (clkdiv[0] >> 8) & 0xFF, clkdiv[1] & 0xFF,
        (origin + prog.wrap_top) & 0xFF,
        (origin + prog.wrap_target) & 0xFF,
        start & 0xFF,
        jmp_pin, out_base, out_count, set_base, set_count, in_base, sideset_base,
        prog.sideset_cfg, shift, pull_thresh & 0x1F, push_thresh & 0x1F,
    ]
    return [wr(sm_base(sm), regs), wr(sm_base(sm) + CHAIN_CFG, [int(chain)])]


def restart_frame(sm_mask: int, fifo_clear_mask: int = 0) -> list:
    return wr(R_RESTART, [(sm_mask & 0xF) | (fifo_clear_mask & 0xF) << 4])


def enable_frame(sm_mask: int, sync_bypass=False) -> list:
    return wr(R_CTRL, [(sm_mask & 0xF) | int(sync_bypass) << 4])


def tx_frame(sm: int, data: bytes) -> list:
    return wr(R_FIFO0 + sm, data)


def rx_frame(sm: int, n: int) -> list:
    return rd(R_FIFO0 + sm, n)


def jtag_shift(tms, tdi) -> bytes:
    """TX bytes for the jtag program from equally long lists of bits, padded with
    TMS = 0 to a multiple of 8 clocks. TDO comes back as one bit per clock, LSB first."""
    n = -len(tms) % 8
    out = 0
    for i, (m, d) in enumerate(zip(list(tms) + [0] * n, list(tdi) + [0] * n)):
        out |= (d | m << 1) << 2 * i
    return out.to_bytes((len(tms) + n) // 4, "little")


def i2c_target_tx(data) -> bytes:
    """TX bytes for i2c_target: each answer in the upper half of its word."""
    return bytes(x for d in data for x in (0, d))


def ps2_encode(byte: int) -> int:
    """TX word for ps2_tx: start, 8 data bits, odd parity, stop, inverted."""
    parity = ~bin(byte).count("1") & 1
    return ~(byte << 1 | parity << 9 | 1 << 10) & 0x7FF


def ps2_decode(word: int):
    """The byte in a 16-bit RX word of ps2_rx, or None if the frame is damaged."""
    f = word >> 5
    ok = not f & 1 and f >> 10 and bin(f >> 1 & 0x1FF).count("1") & 1
    return f >> 1 & 0xFF if ok else None


class Allocator:
    """Packs programs into the two 256-word instruction memories."""

    def __init__(self, size: int = 256):
        self.size = size
        self.next = [0, 0]

    def place(self, prog, sm: int = 0) -> int:
        bank = sm >> 1
        o = self.next[bank]
        if o + len(prog) > self.size:
            raise MemoryError(f"instruction memory full placing {prog.name}")
        self.next[bank] += len(prog)
        return o


class PEA:
    """Synchronous driver. `xfer(list[int]) -> list[int]` performs one
    full-duplex SPI transaction with CS asserted for its whole length."""

    def __init__(self, xfer, sys_hz: float = 50e6):
        self.xfer = xfer
        self.sys_hz = sys_hz
        self.alloc = Allocator()

    def write(self, addr, data):
        self.xfer(wr(addr, data))

    def read(self, addr, n=1):
        return list(self.xfer(rd(addr, n)))[2:]

    def ident(self):
        return self.read(R_ID, 2)

    def load(self, prog, sm: int = 0, origin=None) -> int:
        if origin is None:
            origin = self.alloc.place(prog, sm)
        for f in load_program_frames(prog.relocated(origin), origin, sm):
            self.xfer(f)
        return origin

    def verify(self, prog, sm: int, origin: int) -> bool:
        """Read the program back from SRAM."""
        want = b"".join(w.to_bytes(4, "little") for w in prog.relocated(origin))
        return self.read_memory(origin, len(want), sm) == want

    def load_data(self, data, origin: int, sm: int = 0):
        for f in load_data_frames(data, origin, sm):
            self.xfer(f)

    def read_memory(self, origin: int, nbytes: int, sm: int = 0) -> bytes:
        for f in read_memory_frames(origin, nbytes, sm):
            r = self.xfer(f)
        return bytes(list(r)[2:])

    def line(self, table=None, tick_hz=None, **kw):
        """Load a line-code table and configure the engine."""
        if table is not None:
            for f in line_table_frames(table.words):
                self.xfer(f)
        if tick_hz is not None:
            kw["clkdiv"] = clkdiv_from(self.sys_hz, tick_hz)
        for f in line_config_frames(**kw):
            self.xfer(f)

    def config(self, sm, prog, origin, tick_hz=None, **kw):
        if tick_hz is not None:
            kw["clkdiv"] = clkdiv_from(self.sys_hz, tick_hz)
        for f in sm_config_frames(sm, prog, origin, **kw):
            self.xfer(f)

    def start(self, sm_mask, restart=True, sync_bypass=False):
        if restart:
            self.xfer(restart_frame(sm_mask, sm_mask))
        self.xfer(enable_frame(sm_mask, sync_bypass))

    def send(self, sm, data: bytes):
        self.xfer(tx_frame(sm, data))

    def fifo_status(self):
        s = self.read(R_FIFO_STAT, 2)
        return {"tx_full": s[0] & 0xF, "rx_avail": s[0] >> 4,
                "tx_empty": s[1] & 0xF, "rx_full": s[1] >> 4}

    def recv(self, sm, n, nbytes=1):
        return self.read(R_FIFO0 + sm, n * nbytes)

    def pins_set(self, mask16):
        if mask16 & 0xFF:
            self.write(R_PIN_SET_LO, [mask16 & 0xFF])
        if mask16 >> 8:
            self.write(R_PIN_SET_HI, [mask16 >> 8])

    def pins_clr(self, mask16):
        if mask16 & 0xFF:
            self.write(R_PIN_CLR_LO, [mask16 & 0xFF])
        if mask16 >> 8:
            self.write(R_PIN_CLR_HI, [mask16 >> 8])

    def oe_set(self, mask8):
        self.write(R_OE_SET, [mask8])

    def oe_clr(self, mask8):
        self.write(R_OE_CLR, [mask8])


# ---------------------------------------------------------------------------
# protocol helpers
# ---------------------------------------------------------------------------
def i2c_frame_word(byte: int, *, start=False, stop=False, nack=False, read=False) -> int:
    """16-bit command word for programs/i2c.pea.
    bit0 START, bit1 STOP, bits 2..9 data MSB first, bit10 ACK/NACK bit.
    For reads send byte=0xFF (SDA released) and nack=True on the last byte."""
    if read:
        byte = 0xFF
    w = int(start) | int(stop) << 1
    for i in range(8):
        w |= ((byte >> (7 - i)) & 1) << (2 + i)
    ack_bit = 1 if (nack or not read) else 0   # writes release SDA so the slave can ACK
    w |= ack_bit << 10
    return w


def i2c_decode(word: int):
    """RX word -> (data byte, acked)"""
    return (word >> 1) & 0xFF, (word & 1) == 0


