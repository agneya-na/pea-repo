# SPDX-License-Identifier: Apache-2.0
"""
Tests of the line-code engine and of the protocols built on it.

The reference models here are written from the protocol specifications and do
not use the tables or the compiler in sw/pea/linecode.py, so an error in a
table cannot hide behind an equal error in the test.
"""
import os
import random
import sys
import zlib

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer, with_timeout

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "sw"))
import test as base  # noqa: E402
from pea import asm  # noqa: E402
from pea import host as H  # noqa: E402
from pea import linecode as L  # noqa: E402

PROG_DIR = os.path.join(HERE, "..", "sw", "programs")
SYS_HZ = base.SYS_HZ

TABLE = L.standard_table()


def prog(file, name, **defines):
    return asm.assemble_file(os.path.join(PROG_DIR, file + ".pea"), {**TABLE.names, **defines})[name]


def bits_lsb(data):
    return [b >> i & 1 for b in data for i in range(8)]


def bits_msb(v, n):
    return [v >> i & 1 for i in range(n - 1, -1, -1)]


def crc_msb(bits, width, poly, init):
    """Textbook MSB-first CRC, independent of host.Crc."""
    r = init
    for b in bits:
        top = (r >> (width - 1) & 1) ^ b
        r = (r << 1) & ((1 << width) - 1)
        if top:
            r ^= poly
    return r


async def wire(dut, b, src, dst):
    """Connect uo[src] to ui[dst]."""
    last = None
    while True:
        await RisingEdge(dut.clk)
        v = b.uo(src)
        if v != last:
            b.set_ui(dst, v)
            last = v


async def load_line(b, table, sym_hz, **kw):
    await b.run(H.line_table_frames(table.words))
    await b.run(H.line_config_frames(clkdiv=H.clkdiv_from(SYS_HZ, sym_hz), **kw))


async def rx_all(b, sm, nbytes=4):
    n = await b.rx_count(sm)
    raw = await b.read(H.R_FIFO0 + sm, n * nbytes) if n else []
    return [int.from_bytes(bytes(raw[i:i + nbytes]), "little") for i in range(0, len(raw), nbytes)]


async def wait_irq(b, mask, timeout_us=500):
    for _ in range(timeout_us):
        v = (await b.read(H.R_IRQ))[0] & mask
        if v:
            await b.write(H.R_IRQ, [v])
            return v
    raise AssertionError(f"IRQ {mask:#x} never came")


# ---------------------------------------------------------------------------
# any line code: symbols against direct formulas, and back through the receiver
# ---------------------------------------------------------------------------
def ref_manchester(bits):
    return [x for b in bits for x in ((0, 1) if b else (1, 0))]


def ref_biphase(bits):
    out, lvl = [], 0
    for b in bits:
        lvl ^= 1
        out.append(lvl)
        lvl ^= b
        out.append(lvl)
    return out


def ref_mfm(bits):
    out, prev = [], 0
    for b in bits:
        out += [int(not prev and not b), b]
        prev = b
    return out


def ref_4b5b(bits):
    code = "11110 01001 10100 10101 01010 01011 01110 01111 10010 10011 10110 10111 11010 11011 11100 11101".split()
    out = []
    for i in range(0, len(bits), 4):
        n = bits[i] * 8 + bits[i + 1] * 4 + bits[i + 2] * 2 + bits[i + 3]
        out += [int(c) for c in code[n]]
    return out


def ref_nec(bits):
    return [x for b in bits for x in ((1, 0, 0, 0) if b else (1, 0))]


def ref_usb(bits):
    out, lvl, ones = [], 1, 0
    for b in bits:
        lvl = lvl if b else 1 - lvl
        out.append(lvl)
        ones = ones + 1 if b else 0
        if ones == 6:
            lvl, ones = 1 - lvl, 0
            out.append(lvl)
    return out


# An invented code, never seen by the hardware: differential Manchester that
# adds an extra transition whenever three equal bits came in a row.
def new_tx(s, b):
    lvl, prev, run = s
    if run == 3:
        return L.stuff((lvl ^ 1, prev, 0), lvl ^ 1)
    a = lvl ^ 1 ^ b
    return L.enc((a ^ 1, b, run + 1 if b == prev else 1), a, a ^ 1)


def new_rx(s, y):
    half, lvl, prev, run, bit = s
    if half == 0 and run == 3:
        return L.dec((0, y, prev, 0, 0), end=y == lvl)
    if half == 0:
        return L.dec((1, y, prev, run, int(y != lvl) ^ 1))
    return L.dec((0, y, bit, run + 1 if bit == prev else 1, 0), bit, end=y == lvl)


def ref_new(bits):
    out, lvl, prev, run = [], 0, 0, 0
    for b in bits:
        if run == 3:
            lvl, run = 1 - lvl, 0
            out.append(lvl)
        first = lvl if b else 1 - lvl
        out += [first, 1 - first]
        lvl = 1 - first
        run = run + 1 if b == prev else 1
        prev = b
    return out


NEW_TX = L.Machine(new_tx, {"start": (0, 0, 0)})
NEW_RX = L.Machine(new_rx, {"start": (0, 0, 0, 0, 0)})

CODES = {   # name: encoder, decoder, reference, idle level, first byte
    "manchester": (L.MANCHESTER_TX, L.MANCHESTER_RX, ref_manchester, 1, 0x01),
    "biphase": (L.BIPHASE_TX, L.BIPHASE_RX, ref_biphase, 0, 0x5A),
    "mfm": (L.MFM_TX, L.MFM_RX, ref_mfm, 0, 0xF0),
    "4b5b": (L.X4B5B_TX, L.X4B5B_RX, ref_4b5b, 0, 0x00),
    "nec_ir": (L.NEC_IR_TX, L.NEC_IR_RX, ref_nec, 0, 0x35),
    "usb": (L.USB_TX, L.USB_RX, ref_usb, 1, 0x80),
    "invented": (NEW_TX, NEW_RX, ref_new, 0, 0x02),
}


@cocotb.test()
async def test_any_line_code(dut):
    """Seven line codes (two at gate level), one of them invented for this test, through the same
    hardware: transmitted symbols match a direct formula, the receiver returns
    the data. Only the table changes. Each pair is also proved invertible."""
    b = await base.reset(dut)
    cocotb.start_soon(wire(dut, b, 2, 2))
    period = 48            # slow enough for the host SPI to keep up
    for name, (e, d, ref, idle, first) in CODES.items():
        if base.GL and name not in ("4b5b", "invented"):
            continue
        prefix = L.USB_SYNC if name == "usb" else ()
        ok, _, why = L.prove(e, d, "start", "start", prefix)
        assert ok, f"{name}: {why}"
        await b.write(H.R_CTRL, [0])
        await b.write(H.R_PIN_SET_HI if idle else H.R_PIN_CLR_HI, [1 << 2])
        t = L.LineTable().add(e, TXCODE="start").add(d, RXCODE="start")
        ptx = asm.assemble_file(os.path.join(PROG_DIR, "line.pea"), {**t.names, "WS2812_TX": 0})["line_tx"]
        prx = asm.assemble_file(os.path.join(PROG_DIR, "line.pea"), {**t.names, "WS2812_TX": 0})["line_rx"]
        await b.load(ptx, 0, 2)
        await b.load(prx, 8, 3)
        await b.config(2, ptx, 0, SYS_HZ / 2, autopull=True, pull_thresh=8)
        await b.config(3, prx, 8, SYS_HZ / 2, autopush=True, push_thresh=8, rx_msb_align=True)
        await load_line(b, t, SYS_HZ / period, tx_pin=H.UO(2), rx_pin=H.UI(2), tx_sm=2, rx_sm=3)
        await b.start(0b1100, enable_mask=0b1100)

        data = [first] + [random.choice((random.randrange(256), 0xFF, 0x00)) for _ in range(15)]
        want = ref(bits_lsb(data))
        syms = []

        async def capture():
            while b.uo(2) == idle:
                await RisingEdge(dut.clk)
            await ClockCycles(dut.clk, period // 2)
            for _ in want:
                syms.append(b.uo(2))
                await ClockCycles(dut.clk, period)

        cap = cocotb.start_soon(capture())
        got = []
        left = list(data)
        while left:
            room = 4 - ((await b.read(H.sm_base(2) + H.FIFO_LEVEL))[0] & 7)
            if room:
                await b.write(H.R_FIFO0 + 2, left[:room])
                left = left[room:]
            got += await rx_all(b, 3, 1)
        for _ in range(100):
            got += await rx_all(b, 3, 1)
            if len(got) >= 15:
                break
        await with_timeout(cap, 500, "us")
        assert syms == want, f"{name}: symbols differ from {next(i for i in range(len(want)) if syms[i] != want[i])}: {syms} != {want}, data {data}"
        exp = data[1:] if name == "usb" else data      # SYNC is swallowed by the table
        # a decoder may hold the last bits until more symbols arrive
        assert got[:15] == exp[:15], f"{name}: received {got} instead of {exp}"
        dut._log.info(f"{name}: {len(e)}+{len(d)} states, {len(want)} symbols ok")


@cocotb.test()
async def test_ws2812(dut):
    """Two LEDs: 0 and 1 pulse widths and the 1.25 us bit period."""
    b = await base.reset(dut)
    p = prog("line", "ws2812", TXCODE=0, RXCODE=0)
    await b.load(p, 0, 1)
    await b.config(1, p, 0, SYS_HZ / 4, out_right=False, autopull=True, pull_thresh=24, fifo_bytes=4)
    await load_line(b, TABLE, 2.4e6, tx_pin=H.UO(5), tx_sm=1)
    await b.start(0b0010)
    leds = [0x12F0A5, 0xFF0081]

    async def decode():
        out = []
        for _ in range(48):
            while not b.uo(5):
                await RisingEdge(dut.clk)
            n = 0
            while b.uo(5):
                await RisingEdge(dut.clk)
                n += 1
            ns = n * base.CLK_PS / 1000            # 0.4 or 0.8 us, +-150 ns allowed
            assert abs(ns - 417) <= 60 or abs(ns - 833) <= 60, f"pulse of {ns} ns"
            out.append(int(ns > 625))
        return out

    m = cocotb.start_soon(decode())
    await b.write(H.R_FIFO0 + 1, [x for v in leds for x in (v << 8).to_bytes(4, "little")])
    got = await with_timeout(m, 100, "us")
    assert got == bits_msb(leds[0], 24) + bits_msb(leds[1], 24)


# ---------------------------------------------------------------------------
# HDLC
# ---------------------------------------------------------------------------
def hdlc_frame(data, corrupt=False):
    """Reference: symbols of a frame with flags, stuffing and CRC-16/X-25."""
    bits = bits_lsb(data)
    r = 0xFFFF
    for x in bits:
        r = (r >> 1) ^ (0x8408 if (r ^ x) & 1 else 0)
    r ^= 0xFFFF
    bits += [r >> i & 1 for i in range(16)]
    if corrupt:
        bits[5] ^= 1
    out, ones = [0, 1, 1, 1, 1, 1, 1, 0], 0
    for x in bits:
        out.append(x)
        ones = ones + 1 if x else 0
        if ones == 5:
            out.append(0)
            ones = 0
    return out + [0, 1, 1, 1, 1, 1, 1, 0]


@cocotb.test()
async def test_hdlc(dut):
    """HDLC: flags, stuffing and CRC-16 both ways at 1 Mbit/s, CRC error seen."""
    b = await base.reset(dut)
    b.set_ui(0, 1)
    await b.write(H.R_PIN_SET_HI, [1])
    ptx, prx = prog("hdlc", "hdlc_tx"), prog("hdlc", "hdlc_rx")
    await b.load(ptx, 0, 0)
    await b.load(prx, 40, 1)
    await b.config(0, ptx, 0, SYS_HZ / 2)
    await b.config(1, prx, 40, SYS_HZ / 2)
    crc = H.Crc(16, 0x1021)
    await load_line(b, TABLE, 1e6, tx_pin=H.UO(0), rx_pin=H.UI(0), tx_sm=0, rx_sm=1, crc=crc)
    await b.start(0b0001, enable_mask=0b0001)

    data = [0xFF, 0x3F, 0x7E, 0x00, 0xFC, 0x7D]
    want = hdlc_frame(data)
    syms = []

    async def capture():
        while b.uo(0):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        for _ in want:
            syms.append(b.uo(0))
            await Timer(1000, unit="ns")

    cap = cocotb.start_soon(capture())
    frame = [len(data)] + data
    while frame:
        room = 4 - ((await b.read(H.sm_base(0) + H.FIFO_LEVEL))[0] & 7)
        if room:
            await b.write(H.R_FIFO0, frame[:room])
            frame = frame[room:]
    await with_timeout(cap, 200, "us")
    assert syms == want, f"transmitted frame differs from the reference:\n{syms}\n{want}"

    # the CRC unit now belongs to the receiver
    await b.start(0b0010, enable_mask=0b0010)
    for payload, bad in (([0x3F, 0xFF, 0xFF, 0x12], False), ([0x7E, 0x01], True), ([0x55], False)):
        got = []

        async def drive():
            for s in hdlc_frame(payload, bad):
                b.set_ui(0, s)
                await Timer(1000, unit="ns")
            b.set_ui(0, 1)

        dr = cocotb.start_soon(drive())
        while not dr.done():
            got += await rx_all(b, 1, 1)
        got += await rx_all(b, 1, 1)
        assert await wait_irq(b, 0b11) == (0b10 if bad else 0b01), f"wrong verdict for {payload}"
        if not bad:
            assert got[:-2] == payload, f"{got} instead of {payload} + CRC"


# ---------------------------------------------------------------------------
# USB low speed: a host written from the USB 1.1 specification
# ---------------------------------------------------------------------------
class UsbHost:
    BIT = 1e9 / 1.5e6
    CLKS = SYS_HZ / 1.5e6               # chip clocks per bit

    def __init__(self, b, ppm=0):
        self.b = b
        self.bit = self.BIT * (1 + ppm * 1e-6)

    def lines(self, dm, dp):
        self.b.set_uio(0, dm)
        self.b.set_uio(1, dp)

    def bus(self):
        v = int(self.b.dut.uio_in.value)
        return v & 1, v >> 1 & 1

    async def send(self, pid, bits=(), corrupt=False):
        byte = pid | (~pid & 0xF) << 4
        stream = [0] * 7 + [1] + bits_lsb([byte]) + list(bits)
        if corrupt:
            stream[-3] ^= 1
        for lvl in ref_usb(stream):
            self.lines(lvl, 1 - lvl)
            await Timer(self.bit, unit="ns", round_mode="round")
        self.lines(0, 0)
        await Timer(2 * self.bit, unit="ns", round_mode="round")
        self.lines(1, 0)
        await Timer(self.bit, unit="ns", round_mode="round")

    async def token(self, pid, addr, ep=0):
        bits = [addr >> i & 1 for i in range(7)] + [ep >> i & 1 for i in range(4)]
        await self.send(pid, bits + bits_msb(crc_msb(bits, 5, 0x05, 0x1F) ^ 0x1F, 5))

    async def data(self, pid, payload, corrupt=False):
        bits = bits_lsb(payload)
        await self.send(pid, bits + bits_msb(crc_msb(bits, 16, 0x8005, 0xFFFF) ^ 0xFFFF, 16), corrupt)

    async def receive(self):
        """Returns (pid, payload) or None if the device stays silent for 16 bit times."""
        dut = self.b.dut
        t = 0
        while (int(dut.uio_oe.value) & 3) == 0 or self.bus() == (1, 0):
            await RisingEdge(dut.clk)
            t += 1
            if t > 16 * self.CLKS:
                return None
        assert t >= self.CLKS, f"turnaround too short: {t} clocks after J"
        assert t <= 6.5 * self.CLKS, f"turnaround too long: {t / self.CLKS:.1f} bit times"
        await Timer(self.BIT / 2, unit="ns", round_mode="round")
        raw, lvl, ones, skip = [], 1, 0, False
        while True:
            dm, dp = self.bus()
            if (dm, dp) == (0, 0):
                break
            assert dm != dp, "not differential"
            bit = int(dm == lvl)
            lvl = dm
            if skip:
                assert bit == 0, "bit stuffing error"
                skip = False
            else:
                raw.append(bit)
            ones = ones + 1 if bit else 0
            if ones == 6:
                skip = True
            await Timer(self.BIT, unit="ns", round_mode="round")
            assert len(raw) < 200
        se0 = 0
        while self.bus() == (0, 0):
            await RisingEdge(dut.clk)
            se0 += 1
        assert 1 <= se0 / self.CLKS <= 1.9, f"SE0 for {se0 / self.CLKS:.2f} bits after its first half bit"
        assert self.bus() == (1, 0), "EOP must end in J"
        while int(dut.uio_oe.value) & 3:
            await RisingEdge(dut.clk)
        assert raw[:8] == [0] * 7 + [1], f"SYNC {raw[:8]}"
        by = [sum(x << i for i, x in enumerate(raw[k:k + 8])) for k in range(8, len(raw), 8)]
        assert (len(raw) % 8) == 0, f"{len(raw)} bits"
        assert (by[0] & 0xF) ^ (by[0] >> 4) == 0xF, f"PID {by[0]:#x}"
        if len(by) > 1:
            pb = bits_lsb(by[1:-2])
            assert raw[-16:] == bits_msb(crc_msb(pb, 16, 0x8005, 0xFFFF) ^ 0xFFFF, 16), "CRC16"
        return by[0] & 0xF, by[1:-2]


OUT, IN, SETUP, DATA0, DATA1, ACK, NAK = 1, 9, 13, 3, 11, 2, 10


def pid_byte(p):
    return p | (~p & 0xF) << 4


async def usb_queue(b, pid, payload):
    pkt = [pid_byte(pid), len(payload)] + list(payload)
    pkt += [0] * (-len(pkt) % 4)
    await b.write(H.R_FIFO0, pkt)


async def usb_get(b):
    """The microcontroller side: one received packet -> (token PID, payload)."""
    w = await rx_all(b, 0)
    count = (~w[-1] >> 24) & 0xFF
    raw = b"".join(x.to_bytes(4, "little") for x in w[1:-1])
    tail = count - len(raw)
    raw += (w[-1] & 0xFFFFFF).to_bytes(3, "little")[3 - tail:] if tail else b""
    return w[0] >> 24 & 0xF, list(raw[:-2])


async def usb_setup(b, dut):
    p = prog("usb_dev", "usb_dev")
    await b.load(p, 0, 0)
    await b.config(0, p, 0, 12e6, set_base=H.UIO(0), set_count=2, fifo_bytes=4)
    await load_line(b, TABLE, 1.5e6, tx_pin=H.UIO(0), tx_diff=True, rx_pin=H.UIO(0), rx_pair=True,
                    crc=H.Crc(16, 0x8005), crc_b=H.Crc(5, 0x05))
    return p


@cocotb.test()
async def test_usb_device(dut):
    """USB 1.1 low-speed device: control transfers with a host model that checks
    SYNC, stuffing, CRC, SE0 and turnaround time; address change by patching the
    running program; NAK, wrong address, bad CRC; host clock off by 1 %."""
    b = await base.reset(dut)
    h = UsbHost(b, ppm=10000)
    h.lines(1, 0)
    p = await usb_setup(b, dut)
    await b.start(0b0001)
    await Timer(5, unit="us")

    # SET_ADDRESS 0x2A
    setup = [0x00, 0x05, 0x2A, 0, 0, 0, 0, 0]
    await h.token(SETUP, 0)
    await h.data(DATA0, setup)
    assert await h.receive() == (ACK, [])
    await wait_irq(b, 1)
    assert await usb_get(b) == (SETUP & 0xF, setup)
    await h.token(IN, 0)
    assert await h.receive() == (NAK, []), "nothing queued: must NAK"
    await usb_queue(b, DATA1, [])
    await h.token(IN, 0)
    assert await h.receive() == (DATA1, []), "zero-length status packet"
    await h.send(ACK)
    await wait_irq(b, 2)

    # the microcontroller patches "set y, <address>" in the running program
    a = p.labels["addr"]
    word = p.relocated(0)[a] & ~0x7F | 0x2A
    await b.run(H.load_program_frames([word], a, 0))

    await h.token(SETUP, 0)
    await h.data(DATA0, setup)
    assert await h.receive() is None, "old address must be ignored"

    # GET_DESCRIPTOR, 18 bytes in 8-byte packets; 0xFF runs exercise the stuffing
    setup = [0x80, 0x06, 0x00, 0x01, 0, 0, 0x12, 0]
    desc = [18, 1, 0x10, 0x01, 0, 0, 0, 8, 0xFF, 0xFF, 0xFF, 0x3F, 0xFC, 0xFF, 1, 2, 0, 1]
    await h.token(SETUP, 0x2A)
    await h.data(DATA0, setup)
    assert await h.receive() == (ACK, [])
    await wait_irq(b, 1)
    assert await usb_get(b) == (SETUP & 0xF, setup)
    got, tog = [], DATA1
    for i in range(0, 18, 8):
        await usb_queue(b, tog, desc[i:i + 8])
        await h.token(IN, 0x2A)
        pid, pl = await h.receive()
        assert pid == tog
        got += pl
        await h.send(ACK)
        await wait_irq(b, 2)
        tog = DATA0 if tog == DATA1 else DATA1
    assert got == desc, f"descriptor {got}"
    await h.token(OUT, 0x2A)                        # status stage
    await h.data(DATA1, [])
    assert await h.receive() == (ACK, [])
    await wait_irq(b, 1)
    assert await usb_get(b) == (OUT, [])

    # a damaged packet gets no answer and is reported
    await h.token(OUT, 0x2A)
    await h.data(DATA0, [1, 2, 3], corrupt=True)
    assert await h.receive() is None
    await wait_irq(b, 4)
    await rx_all(b, 0)
    # random payloads of every length
    for n in (0, 8) if base.GL else range(9):
        pl = [random.choice((0xFF, 0x7F, random.randrange(256))) for _ in range(n)]
        await h.token(OUT, 0x2A)
        await h.data(DATA0, pl)
        assert await h.receive() == (ACK, [])
        await wait_irq(b, 1)
        assert await usb_get(b) == (OUT, pl)
        await usb_queue(b, DATA0, pl)
        await h.token(IN, 0x2A)
        assert await h.receive() == (DATA0, pl)


# ---------------------------------------------------------------------------
# CAN 2.0A: a node written from the specification
# ---------------------------------------------------------------------------
class CanBus:
    """Wired-AND bus of the chip (uo[0] -> ui[0]) and one reference node."""

    def __init__(self, b, rate):
        self.b, self.other = b, 1
        self.bit = 1e9 / rate

    async def run(self):
        last = None
        while True:
            await RisingEdge(self.b.dut.clk)
            v = self.level()
            if v != last:
                self.b.set_ui(0, v)
                last = v

    def level(self):
        return self.b.uo(0) & self.other

    @staticmethod
    def frame(ident, data, rtr=0):
        bits = [0] + bits_msb(ident, 11) + [rtr, 0, 0] + bits_msb(len(data), 4)
        for x in data:
            bits += bits_msb(x, 8)
        return bits + bits_msb(crc_msb(bits, 15, 0x4599, 0), 15)

    @staticmethod
    def stuff(bits):
        out, run, last = [], 0, None
        for x in bits:
            out.append(x)
            run = run + 1 if x == last else 1
            last = x
            if run == 5:
                out.append(1 - x)
                last, run = 1 - x, 1
        return out

    async def send(self, bits):
        """Send a stuffed frame; returns ('lost', position) or ('ack'|'noack')."""
        for i, x in enumerate(self.stuff(bits)):
            self.other = x
            await Timer(self.bit * 0.7, unit="ns", round_mode="round")
            if x and not self.level():
                self.other = 1
                return "lost", i
            await Timer(self.bit * 0.3, unit="ns", round_mode="round")
        self.other = 1
        await Timer(self.bit * 1.5, unit="ns", round_mode="round")
        ack = self.level()
        await Timer(self.bit * 0.5, unit="ns", round_mode="round")
        await Timer(self.bit * 0.5, unit="ns", round_mode="round")
        assert self.level() == 1, "acknowledge delimiter must be recessive"
        await Timer(self.bit * 11, unit="ns", round_mode="round")
        return "noack" if ack else "ack"

    async def receive(self, ack=True):
        """Receive the chip's frame, acknowledge it, return (id, data)."""
        while self.level():
            await RisingEdge(self.b.dut.clk)
        await Timer(self.bit / 2, unit="ns", round_mode="round")
        bits, run, last, need = [], 0, None, 19
        while True:
            x = self.level()
            if run == 5:
                assert x != last, "stuff error"
                run = 1
            else:
                bits.append(x)
                run = run + 1 if x == last else 1
            last = x
            if len(bits) == 19:
                need = 19 + 8 * int("".join(map(str, bits[15:19])), 2) + 15
            if len(bits) == need and need > 19 and run < 5:
                break
            await Timer(self.bit, unit="ns", round_mode="round")
        assert bits == self.frame(int("".join(map(str, bits[1:12])), 2),
                                  [int("".join(map(str, bits[k:k + 8])), 2) for k in range(19, need - 15, 8)]), "CRC"
        await Timer(self.bit, unit="ns", round_mode="round")
        assert self.level() == 1, "CRC delimiter"
        await Timer(self.bit / 2, unit="ns", round_mode="round")
        self.other = 0 if ack else 1
        await Timer(self.bit, unit="ns", round_mode="round")
        self.other = 1
        t = 0
        while t < 9:
            await Timer(self.bit / 2, unit="ns", round_mode="round")
            assert self.level() == 1, "end of frame disturbed"
            await Timer(self.bit / 2, unit="ns", round_mode="round")
            t += 1
        return int("".join(map(str, bits[1:12])), 2), [int("".join(map(str, bits[k:k + 8])), 2)
                                                       for k in range(19, need - 15, 8)]


async def can_queue(b, ident, data):
    head = [0] + bits_msb(ident, 11) + [0, 0, 0] + bits_msb(len(data), 4)
    w = len(data) << 24 | int("".join(map(str, head)), 2) << 5
    out = list(w.to_bytes(4, "little"))
    for i in range(0, len(data), 4):
        out += list(int.from_bytes(bytes((list(data[i:i + 4]) + [0] * 4)[:4]), "big").to_bytes(4, "little"))
    await b.write(H.R_FIFO0, out)


async def can_get(b):
    w = await rx_all(b, 0)
    n = w[0] & 0xF
    raw = b"".join(x.to_bytes(4, "big") for x in w[1:-1])
    if n % 4:
        raw += w[-1].to_bytes(4, "big")[4 - n % 4:]
    return w[0] >> 7 & 0x7FF, list(raw[:n])


@cocotb.test()
async def test_can_node(dut):
    """CAN 2.0A at 500 kbit/s against a reference node: receive and acknowledge,
    CRC error, transmit with and without an acknowledge, lost arbitration."""
    b = await base.reset(dut)
    await b.write(H.R_PIN_SET_HI, [1])
    b.set_ui(0, 1)
    rate = 500e3
    bus = CanBus(b, rate)
    cocotb.start_soon(bus.run())
    p = prog("can", "can_node")
    await b.load(p, 0, 0)
    await b.config(0, p, 0, 16 * rate, set_base=H.UO(0), set_count=1, jmp_pin=H.UI(0),
                   out_right=False, in_right=False, fifo_bytes=4)
    await load_line(b, TABLE, rate, tx_pin=H.UO(0), rx_pin=H.UI(0), arbitrate=True,
                    crc=H.Crc(15, 0x4599, ones=False, invert=False))
    await b.start(0b0001)
    await Timer(30, unit="us")

    for ident, data in ((0x123, [0xDE, 0xAD]), (0x7F0, []), (0x000, [0] * 8), (0x555, [1, 2, 3, 0xFF, 0xFF]),
                        (random.randrange(2048), [random.randrange(256) for _ in range(8)])):
        assert await bus.send(bus.frame(ident, data)) == "ack", f"no ACK for {ident:#x}"
        await wait_irq(b, 1)
        assert await can_get(b) == (ident, data)

    f = bus.frame(0x321, [0x55, 0xAA])
    f[-4] ^= 1
    assert await bus.send(f) == "noack", "a bad CRC must not be acknowledged"
    await wait_irq(b, 2)
    await rx_all(b, 0)

    for ident, data in ((0x0F1, [0x00, 0xFF, 0x0F]), (0x7FF, [0xFF] * 8), (0x400, []),
                        (random.randrange(2048), [random.randrange(256) for _ in range(7)])):
        r = cocotb.start_soon(bus.receive())
        await can_queue(b, ident, data)
        assert await with_timeout(r, 500, "us") == (ident, data)
        await wait_irq(b, 4)

    r = cocotb.start_soon(bus.receive(ack=False))
    await can_queue(b, 0x100, [7])
    assert await with_timeout(r, 500, "us") == (0x100, [7])
    await wait_irq(b, 16)

    # both start in the same bit; the reference node has the lower identifier
    async def rival():
        while b.uo(0):
            await RisingEdge(dut.clk)
        return await bus.send(bus.frame(0x0AA, [0x11]))

    r = cocotb.start_soon(rival())
    await can_queue(b, 0x0AB, [0x22])
    assert await with_timeout(r, 500, "us") == "noack", "the loser must not disturb the winner"
    await wait_irq(b, 8)
    r = cocotb.start_soon(bus.receive())            # send again
    await can_queue(b, 0x0AB, [0x22])
    assert await with_timeout(r, 500, "us") == (0x0AB, [0x22])


# ---------------------------------------------------------------------------
# 10BASE-T transmit
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_ethernet_tx(dut):
    """10BASE-T frames from the chip's memory: Manchester, preamble, CRC-32, TP_IDL,
    the shortest frame and the longest that fits. One state machine sends them;
    its sibling and the others are free, here SM2 runs a UART at the same time.
    Half bits of exactly two clocks need a 40 MHz clock."""
    b = await base.reset(dut, 25000)
    eth, uart = prog("eth_tx", "eth_tx"), base.PROGS["uart_tx"]
    await b.load(eth, 0, 3)
    await b.run(H.sm_config_frames(3, eth, 0, clkdiv=(2, 0), set_base=H.UO(0), set_count=2, fifo_bytes=2))
    await b.load(uart, 100, 0)
    await b.run(H.sm_config_frames(0, uart, 100, clkdiv=(5, 0), out_base=H.UO(4), out_count=1,
                                   sideset_base=H.UO(4)))
    await b.run(H.line_table_frames(TABLE.words))
    await b.run(H.line_config_frames(clkdiv=(2, 0), tx_pin=H.UO(0), tx_diff=True, tx_sm=3,
                                     crc=H.Crc(32, 0x04C11DB7)))
    await b.write(H.R_PIN_SET_HI, [1 << 4])
    await b.start(0b1001)
    half = 50

    async def decode():
        while not (b.uo(0) or b.uo(1)):
            await RisingEdge(dut.clk)
        await Timer(12, unit="ns")          # seen one clock late: now 37 ns into the half bit
        bits = []
        while True:
            x = b.uo(0)
            assert b.uo(1) == 1 - x, "not differential"
            await Timer(half, unit="ns", round_mode="round")
            y = b.uo(0)
            if x == y:
                return bits
            bits.append(y)
            await Timer(half, unit="ns", round_mode="round")

    b.half = 100                                     # host SPI at 5 MHz
    space = 4 * (256 - len(eth)) - 8
    for payload in (46,) if base.GL else (46, space - 14):
        frame = [0xFF] * 6 + [2, 0, 0, 0, 0, 1] + [0x08, 0x00] + [random.randrange(256) for _ in range(payload)]
        await b.run(H.load_data_frames(H.ETH_PREAMBLE + bytes(frame), len(eth), 3))
        m = cocotb.start_soon(decode())
        text = [random.randrange(256) for _ in range(3)]
        u = cocotb.start_soon(base.uart_decode(lambda: b.uo(4), 1e6, 3))
        await b.write(H.R_FIFO0, text)
        await b.write(H.R_FIFO0 + 3, [len(eth), len(frame) // 4 - 1])
        bits = await with_timeout(m, 1000, "us")
        assert bits[:64] == [1, 0] * 31 + [1, 1], "preamble"
        by = [sum(x << i for i, x in enumerate(bits[k:k + 8])) for k in range(64, len(bits), 8)]
        assert by[:-4] == frame, f"{len(by)} bytes"
        assert int.from_bytes(bytes(by[-4:]), "little") == zlib.crc32(bytes(frame)), "FCS"
        assert await with_timeout(u, 100, "us") == text, "UART beside it"
        assert (await b.read(H.R_IRQ))[0] == 1
        await b.write(H.R_IRQ, [1])
    dut._log.info(f"longest frame {len(frame)} bytes")


@cocotb.test()
async def test_capture(dut):
    """Logic analyser: samples exactly 8 clocks apart, stored in program memory and
    read back in one burst, while the sibling runs its program from the same memory."""
    b = await base.reset(dut)
    cap = prog("capture", "capture")
    blink = asm.assemble(".program t\n set pins, 1\n set pins, 0\n")["t"]
    await b.load(cap, 0, 0)
    await b.load(blink, 20, 1)
    await b.run(H.sm_config_frames(1, blink, 20, clkdiv=(3, 0), set_base=H.UO(1), set_count=1))
    await b.run(H.sm_config_frames(0, cap, 0, clkdiv=(2, 0), in_base=H.UI(0), jmp_pin=H.UI(4), fifo_bytes=2))
    words = 12 if base.GL else 230
    await b.start(0b0011)
    await b.run(H.load_data_frames([0] * 4, (24 + words) & 0xFF))    # read ahead by the burst below
    await b.write(H.R_FIFO0, [24, words - 1])
    lfsr, seen = 1, []                               # ui[3:0]: pseudo-random, new every clock
    for n in range(40 + 8 * 2 * words):
        await FallingEdge(dut.clk)
        lfsr = lfsr >> 1 ^ (0xB400 if lfsr & 1 else 0)
        seen.append(lfsr & 15)
        b.ui = b.ui & 0xE0 | 1 << 4 | lfsr & 15
        dut.ui_in.value = b.ui
    assert (await b.read(H.R_IRQ))[0] == 2, "not finished"
    for f in H.read_memory_frames(24, 4 * words, 0):
        raw = (await b.xfer(f))[2:]
    got = [raw[i] & 15 for i in range(0, len(raw), 2)]
    fits = [k for k in range(40) if seen[k::8][:len(got)] == got]
    assert len(fits) == 1, f"samples are not 8 clocks apart: {got[:8]}"
    assert all(raw[i] >> 4 & 1 for i in range(0, len(raw), 2)), "trigger pin"
