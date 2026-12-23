# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

# SPDX-FileCopyrightText: © 2026 PEA authors
# SPDX-License-Identifier: Apache-2.0

import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer, with_timeout

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sw"))
from pea import asm  # noqa: E402
from pea import host as H  # noqa: E402

# the clock the layout is signed off for (info.yaml, src/config.json); test_line
# also runs one test at 40 MHz
CLK_PS = 2 * round(5e11 / float(os.environ.get("PEA_HZ", "50e6")))
SYS_HZ = 1e12 / CLK_PS
GL = os.environ.get("GATES") == "yes"     # gate level is slow: some tests then do less

PROGS = {}
for _f in ("uart_tx", "uart_rx", "spi", "i2c"):
    PROGS.update(asm.assemble_file(os.path.join(HERE, "..", "sw", "programs", _f + ".pea")))


# ---------------------------------------------------------------------------
# testbench helpers
# ---------------------------------------------------------------------------
class Bench:
    CS, SCK, MOSI, MISO = 7, 6, 5, 7

    def __init__(self, dut, spi_half_ns=110):
        self.dut = dut
        self.half = spi_half_ns
        self.ui = 1 << self.CS
        self.od_low = 0
        self.tb_uio = 0

    # --- raw pins --------------------------------------------------------
    def set_ui(self, bit, v):
        self.ui = (self.ui & ~(1 << bit)) | ((v & 1) << bit)
        self.dut.ui_in.value = self.ui

    def set_uio(self, bit, v):
        self.tb_uio = (self.tb_uio & ~(1 << bit)) | ((v & 1) << bit)
        self.dut.tb_uio.value = self.tb_uio

    def set_od_low(self, bit, v):
        self.od_low = (self.od_low & ~(1 << bit)) | ((v & 1) << bit)
        self.dut.od_low.value = self.od_low

    def uo(self, bit):
        return (int(self.dut.uo_out.value) >> bit) & 1

    def uio_out(self, bit):
        return (int(self.dut.uio_out.value) >> bit) & 1

    def uio_in(self, bit):
        return (int(self.dut.uio_in.value) >> bit) & 1

    # --- host SPI --------------------------------------------------------
    async def xfer(self, frame):
        self.set_ui(self.SCK, 0)
        self.set_ui(self.CS, 0)
        await Timer(self.half, unit="ns")
        resp = []
        for b in frame:
            r = 0
            for i in range(7, -1, -1):
                self.set_ui(self.MOSI, (b >> i) & 1)
                await Timer(self.half, unit="ns")
                r = (r << 1) | self.uo(self.MISO)
                self.set_ui(self.SCK, 1)
                await Timer(self.half, unit="ns")
                self.set_ui(self.SCK, 0)
            resp.append(r)
        await Timer(self.half, unit="ns")
        self.set_ui(self.CS, 1)
        await Timer(2 * self.half, unit="ns")
        return resp

    async def run(self, frames):
        for f in frames:
            await self.xfer(f)

    async def write(self, addr, data):
        await self.xfer(H.wr(addr, data))

    async def read(self, addr, n=1):
        return (await self.xfer(H.rd(addr, n)))[2:]

    async def load(self, prog, origin, sm=0):
        await self.run(H.load_program_frames(prog.relocated(origin), origin, sm))

    async def config(self, sm, prog, origin, tick_hz, **kw):
        await self.run(H.sm_config_frames(sm, prog, origin,
                                          clkdiv=H.clkdiv_from(SYS_HZ, tick_hz), **kw))

    async def start(self, mask, enable_mask=None):
        await self.xfer(H.restart_frame(mask, mask))
        cur = (await self.read(H.R_CTRL))[0]
        en = cur | mask if enable_mask is None else enable_mask
        await self.xfer(H.enable_frame(en))

    async def rx_count(self, sm):
        lvl = (await self.read(H.sm_base(sm) + H.FIFO_LEVEL))[0]
        return lvl >> 4

    async def wait_rx(self, sm, n, timeout_us=2000):
        for _ in range(timeout_us):
            if await self.rx_count(sm) >= n:
                return
            await Timer(1, unit="us")
        raise AssertionError(f"SM{sm}: RX FIFO never reached {n} entries")


async def reset(dut, clk_ps=None):
    cocotb.start_soon(Clock(dut.clk, clk_ps or CLK_PS, unit="ps").start())
    b = Bench(dut)
    dut.ena.value = 1
    dut.ui_in.value = b.ui
    dut.tb_uio.value = 0
    dut.od_mask.value = 0
    dut.od_low.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return b


# ---------------------------------------------------------------------------
# protocol models
# ---------------------------------------------------------------------------
async def uart_decode(get_bit, baud, n):
    bit_ns = round(1e9 / baud, 3)
    out = []
    while len(out) < n:
        while get_bit() == 1:
            await Timer(10, unit="ns")
        await Timer(bit_ns * 1.5, unit="ns", round_mode="round")
        v = 0
        for i in range(8):
            v |= get_bit() << i
            await Timer(bit_ns, unit="ns", round_mode="round")
        assert get_bit() == 1, f"UART stop bit low after byte {v:#04x}"
        out.append(v)
    return out


async def uart_send(bench, bit, baud, data, stop_ok=True):
    bit_ns = 1e9 / baud
    for v in data:
        bench.set_ui(bit, 0)
        await Timer(bit_ns, unit="ns")
        for i in range(8):
            bench.set_ui(bit, (v >> i) & 1)
            await Timer(bit_ns, unit="ns")
        bench.set_ui(bit, 1 if stop_ok else 0)
        await Timer(bit_ns, unit="ns")
        bench.set_ui(bit, 1)
        await Timer(bit_ns, unit="ns")


async def spi_slave(bench, mode, replies, nbytes, sck=0, mosi=1, miso=2, cs=3):
    """SPI slave on uio pins; returns the bytes it received."""
    dut = bench.dut
    cpol, cpha = mode >> 1, mode & 1
    stream = []
    for r in replies:
        stream += [(r >> (7 - i)) & 1 for i in range(8)]
    stream += [0] * 16
    ptr = 0
    got, rxv, nb = [], 0, 0
    while bench.uio_out(cs) == 1:
        await RisingEdge(dut.clk)
    if cpha == 0:
        bench.set_uio(miso, stream[0])
        ptr = 1
    prev = bench.uio_out(sck)
    while len(got) < nbytes:
        await RisingEdge(dut.clk)
        s = bench.uio_out(sck)
        if s == prev:
            continue
        leading = prev == cpol
        prev = s
        sample = leading if cpha == 0 else not leading
        if sample:
            rxv = (rxv << 1) | bench.uio_out(mosi)
            nb += 1
            if nb == 8:
                got.append(rxv)
                rxv, nb = 0, 0
        else:
            bench.set_uio(miso, stream[ptr])
            ptr += 1
    return got


class I2CSlave:
    """Register-style I2C device (like an EEPROM / sensor) on open-drain uio lines."""

    def __init__(self, bench, addr7, sda=4, scl=5, stretch_clks=0):
        self.b = bench
        self.addr = addr7
        self.sda, self.scl = sda, scl
        self.stretch = stretch_clks
        self.mem = {}
        self.ptr = 0
        self.log = []
        self.stretched = 0

    async def run(self):
        b, dut = self.b, self.b.dut
        mode, bitc, sh, rw, first, nack, tx = "idle", 0, 0, 0, True, False, 0
        psda, pscl = 1, 1
        stretch_left = 0
        while True:
            await RisingEdge(dut.clk)
            if stretch_left:
                stretch_left -= 1
                if stretch_left == 0:
                    b.set_od_low(self.scl, 0)
            sda, scl = b.uio_in(self.sda), b.uio_in(self.scl)
            if scl and pscl and psda and not sda:          # START / repeated START
                mode, bitc, sh, first = "addr", 0, 0, True
                b.set_od_low(self.sda, 0)
                self.log.append("S")
            elif scl and pscl and not psda and sda:        # STOP
                mode = "idle"
                b.set_od_low(self.sda, 0)
                self.log.append("P")
            elif scl and not pscl:                         # rising SCL
                if mode in ("addr", "write"):
                    if bitc < 8:
                        sh = (sh << 1) | sda
                    bitc += 1
                elif mode == "read":
                    if bitc == 8:
                        nack = bool(sda)
                    bitc += 1
            elif not scl and pscl:                         # falling SCL
                if mode in ("addr", "write"):
                    if bitc == 8:
                        if mode == "addr":
                            if (sh >> 1) == self.addr:
                                rw = sh & 1
                                b.set_od_low(self.sda, 1)  # ACK
                            else:
                                mode = "idle"
                        else:
                            if first:
                                self.ptr = sh
                                first = False
                            else:
                                self.mem[self.ptr] = sh
                                self.ptr = (self.ptr + 1) & 0xFF
                            b.set_od_low(self.sda, 1)
                        self.log.append(sh)
                    elif bitc == 9:
                        b.set_od_low(self.sda, 0)
                        if self.stretch:
                            b.set_od_low(self.scl, 1)
                            stretch_left = self.stretch
                            self.stretched += 1
                        bitc, sh = 0, 0
                        if mode == "addr" and rw:
                            mode = "read"
                            tx = self.mem.get(self.ptr, 0)
                            self.ptr = (self.ptr + 1) & 0xFF
                            b.set_od_low(self.sda, 1 - ((tx >> 7) & 1))
                        elif mode == "addr":
                            mode = "write"
                elif mode == "read":
                    if bitc < 8:
                        b.set_od_low(self.sda, 1 - ((tx >> (7 - bitc)) & 1))
                    elif bitc == 8:
                        b.set_od_low(self.sda, 0)
                    else:
                        if nack:
                            mode = "idle"
                            b.set_od_low(self.sda, 0)
                        else:
                            tx = self.mem.get(self.ptr, 0)
                            self.ptr = (self.ptr + 1) & 0xFF
                            bitc = 0
                            b.set_od_low(self.sda, 1 - ((tx >> 7) & 1))
            psda, pscl = sda, scl


# ---------------------------------------------------------------------------
# tests
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_registers(dut):
    """ID, version, config read-back, host pin control."""
    b = await reset(dut)
    assert await b.read(H.R_ID, 2) == [0x50, 0x03]

    regs = [0x34, 0x12, 0x80, 0x2A, 0x05, 0x07, 0x11, 0x03, 0x08, 0x04, 0x05, 0x10, 0x09, 0x1B, 0xC6, 0x08, 0x10]
    for sm in range(4):
        await b.write(H.sm_base(sm), regs)
        got = await b.read(H.sm_base(sm), len(regs))
        assert got == regs, f"SM{sm} readback {got}"

    await b.write(H.R_PIN_SET_LO, [0xA5])
    await b.write(H.R_OE_SET, [0xF0])
    await b.write(H.R_PIN_SET_HI, [0x7F])
    await ClockCycles(dut.clk, 2)
    assert int(dut.uio_out.value) == 0xA5
    assert int(dut.uio_oe.value) == 0xF0
    assert int(dut.uo_out.value) & 0x7F == 0x7F
    await b.write(H.R_PIN_CLR_LO, [0x05])
    await b.write(H.R_OE_CLR, [0x30])
    await ClockCycles(dut.clk, 2)
    assert int(dut.uio_out.value) == 0xA0
    assert int(dut.uio_oe.value) == 0xC0
    assert await b.read(H.R_PIN_SET_LO) == [0xA0]


@cocotb.test()
async def test_uart_tx(dut):
    """UART TX at 1 Mbaud on uo[0], fractional divider."""
    await uart_tx_check(dut, 1_000_000)


@cocotb.test(skip=GL)
async def test_uart_tx_115200(dut):
    """The usual baud rate, for which the divider is not a round number."""
    await uart_tx_check(dut, 115_200)


async def uart_tx_check(dut, baud):
    b = await reset(dut)
    p = PROGS["uart_tx"]
    await b.load(p, 0)
    await b.config(0, p, 0, 8 * baud, out_base=H.UO(0), out_count=1, sideset_base=H.UO(0))
    await b.start(0b0001)
    msg = list(b"PEA\x00\xff\x5a")
    mon = cocotb.start_soon(uart_decode(lambda: b.uo(0), baud, len(msg)))
    for i in range(0, len(msg), 4):
        await b.write(H.R_FIFO0 + 0, msg[i:i + 4])
        await Timer(40e6 // baud, unit="us")
    got = await with_timeout(mon, 200e6 // baud, "us")
    assert got == msg, f"got {got}"


@cocotb.test()
async def test_uart_rx(dut):
    """UART RX at 1 Mbaud on ui[0], including a framing error that must be dropped."""
    b = await reset(dut)
    baud = 1_000_000
    b.set_ui(0, 1)
    p = PROGS["uart_rx"]
    await b.load(p, 10)
    await b.config(1, p, 10, 8 * baud, in_base=H.UI(0), jmp_pin=H.UI(0))
    await b.start(0b0010)
    await uart_send(b, 0, baud, [0x41, 0x00])
    await b.wait_rx(1, 2)
    got = await b.read(H.R_FIFO0 + 1, 2)
    await uart_send(b, 0, baud, [0x99], stop_ok=False)       # framing error
    await uart_send(b, 0, baud, [0xFF, 0xC3])
    await b.wait_rx(1, 2)
    got += await b.read(H.R_FIFO0 + 1, 2)
    assert got == [0x41, 0x00, 0xFF, 0xC3], f"got {[hex(x) for x in got]}"
    assert await b.rx_count(1) == 0


@cocotb.test()
async def test_spi_modes(dut):
    """SPI master modes 0-3, full duplex, 2.5 MHz SCK on uio[0..2], CS on uio[3] (host)."""
    b = await reset(dut)
    for mode in range(4):
        p = PROGS[f"spi_mode{mode}"]
        sm = mode                      # exercise every state machine
        origin = 20 + 3 * mode
        await b.load(p, origin, sm)
        await b.config(sm, p, origin, 4 * 2.5e6,
                       out_base=H.UIO(1), out_count=1, in_base=H.UIO(2),
                       sideset_base=H.UIO(0), out_right=False, in_right=False,
                       autopull=True, autopush=True, pull_thresh=8, push_thresh=8,
                       tx_msb_align=True)
        await b.write(H.R_PIN_SET_LO, [1 << 3])
        await b.write(H.R_OE_SET, [0b1011])
        await b.start(1 << sm, enable_mask=1 << sm)
        await ClockCycles(dut.clk, 20)
        assert b.uio_out(0) == (mode >> 1), "SCK idle level"

        tx = [random.randrange(256) for _ in range(4)]
        rep = [random.randrange(256) for _ in range(4)]
        slave = cocotb.start_soon(spi_slave(b, mode, rep, 4))
        await b.write(H.R_PIN_CLR_LO, [1 << 3])
        got_host = []
        for j in range(0, 4, 2):                 # RX FIFO is 2 deep
            await b.write(H.R_FIFO0 + sm, tx[j:j + 2])
            await b.wait_rx(sm, 2)
            got_host += await b.read(H.R_FIFO0 + sm, 2)
        await b.write(H.R_PIN_SET_LO, [1 << 3])
        got_slave = await with_timeout(slave, 50, "us")
        dut._log.info(f"mode {mode}: MOSI {tx} -> slave {got_slave}; MISO {rep} -> host {got_host}")
        assert got_slave == tx, f"mode {mode}: slave got {got_slave}, expected {tx}"
        assert got_host == rep, f"mode {mode}: host got {got_host}, expected {rep}"
        await b.write(H.R_CTRL, [0])


async def i2c_xfer(b, sm, words):
    """Send I2C command words (2 at a time: RX FIFO depth), return (byte, ack) list."""
    out = []
    for i in range(0, len(words), 2):
        chunk = words[i:i + 2]
        data = []
        for w in chunk:
            data += [w & 0xFF, w >> 8]
        await b.write(H.R_FIFO0 + sm, data)
        await b.wait_rx(sm, len(chunk), timeout_us=3000)
        raw = await b.read(H.R_FIFO0 + sm, 2 * len(chunk))
        out += [H.i2c_decode(raw[j] | raw[j + 1] << 8) for j in range(0, len(raw), 2)]
    return out


@cocotb.test()
async def test_i2c(dut):
    """I2C controller at 400 kHz: register write, repeated-start read, NACK, clock stretching."""
    await i2c_check(dut, 400e3)


@cocotb.test(skip=GL)
async def test_i2c_100k(dut):
    """The same at 100 kHz."""
    await i2c_check(dut, 100e3)


async def i2c_check(dut, scl):
    b = await reset(dut)
    dut.od_mask.value = 0b0011_0000
    slave = I2CSlave(b, 0x50, sda=4, scl=5, stretch_clks=150)
    cocotb.start_soon(slave.run())
    p = PROGS["i2c"]
    await b.load(p, 0, 3)
    await b.config(3, p, 0, 11 * scl,
                   out_base=H.UIO(4), out_count=1, set_base=H.UIO(4), set_count=1,
                   in_base=H.UIO(4), sideset_base=H.UIO(5),
                   out_right=True, in_right=False, fifo_bytes=2)
    await b.start(0b1000)
    W = H.i2c_frame_word

    # write 0xA5, 0x3C to registers 0x10, 0x11
    res = await i2c_xfer(b, 3, [W(0xA0, start=True), W(0x10), W(0xA5), W(0x3C, stop=True)])
    assert all(ack for _, ack in res), f"missing ACK: {res}"
    assert slave.mem == {0x10: 0xA5, 0x11: 0x3C}, slave.mem
    assert slave.stretched > 0

    # set pointer, repeated start, read two bytes
    res = await i2c_xfer(b, 3, [W(0xA0, start=True), W(0x10), W(0xA1, start=True),
                                W(0, read=True), W(0, read=True, nack=True, stop=True)])
    data = [d for d, _ in res[3:]]
    assert data == [0xA5, 0x3C], f"read back {res}"
    assert [a for _, a in res[:3]] == [True] * 3

    # nobody at 0x51 -> NACK
    res = await i2c_xfer(b, 3, [W(0xA2, start=True, stop=True)])
    assert res[0][1] is False, "expected NACK"
    assert slave.log[-1] == "P"


@cocotb.test()
async def test_chain_bridge(dut):
    """UART RX (SM0, ui[1]) chained into UART TX (SM1, uo[1]): a 1 Mbaud repeater
    that runs with no host traffic at all."""
    b = await reset(dut)
    baud = 1_000_000
    b.set_ui(1, 1)
    rx, tx = PROGS["uart_rx"], PROGS["uart_tx"]
    await b.load(rx, 0)
    await b.load(tx, len(rx))
    await b.config(0, rx, 0, 8 * baud, in_base=H.UI(1), jmp_pin=H.UI(1), chain=True)
    await b.config(1, tx, len(rx), 8 * baud, out_base=H.UO(1), out_count=1, sideset_base=H.UO(1))
    await b.start(0b0011)
    msg = [random.randrange(256) for _ in range(8)]
    mon = cocotb.start_soon(uart_decode(lambda: b.uo(1), baud, len(msg)))
    await uart_send(b, 1, baud, msg)
    got = await with_timeout(mon, 100, "us")
    assert got == msg, f"bridge output {got} != {msg}"


@cocotb.test()
async def test_chain_and_host(dut):
    """The host and a chained state machine write the same TX FIFO, now and then in
    the same clock. No word of the host is lost or out of order. The reader keeps
    the odd words, which are the host's, in program memory."""
    b = await reset(dut)
    p = asm.assemble(""".program src
        mov isr, null
        push [6]
    .program sink
        set y, 64
    .wrap_target
    again:
        pull
        mov isr, osr
        out x, 1
        jmp !x, again
        mov mem[y++], isr
    .wrap
    """)
    await b.load(p["src"], 0, 0)
    await b.load(p["sink"], 10, 1)
    await b.run(H.sm_config_frames(0, p["src"], 0, clkdiv=(2, 37), chain=True))      # all phases
    await b.run(H.sm_config_frames(1, p["sink"], 10, clkdiv=(2, 0), fifo_bytes=4))
    n = 10 if GL else 150
    await b.run(H.load_data_frames(bytes(4), 64 + n, 0))      # the read below looks one word ahead
    await b.start(0b0011)
    words = [random.getrandbits(31) << 1 | 1 for _ in range(n)]
    b.half = 107                                 # not a multiple of the clock: words end at any phase
    await b.write(H.R_FIFO0 + 1, [w >> k & 0xFF for w in words for k in (0, 8, 16, 24)])
    await ClockCycles(dut.clk, 60)
    await b.write(H.R_CTRL, [0])
    await b.write(H.R_IMEM_ADDR, [64])
    raw = bytes(await b.read(H.R_IMEM_DATA, 4 * n))
    got = [int.from_bytes(raw[k:k + 4], "little") for k in range(0, 4 * n, 4)]
    assert got == words, f"{sum(a != b for a, b in zip(got, words))} words of the host differ"


@cocotb.test()
async def test_irq_handshake(dut):
    """SM0 raises IRQ 3 and waits for it to be cleared; SM1 waits on IRQ 3 (clearing it)
    then pulses a pin. Checks IRQ set/wait/clear and host IRQ read/force."""
    b = await reset(dut)
    src = """
    .program a
    .wrap_target
        irq wait 3
        set pins, 1
        set pins, 0
    .wrap
    .program b
    .wrap_target
        wait 1 irq 3
        set pins, 1 [3]
        set pins, 0 [3]
    .wrap
    """
    progs = asm.assemble(src)
    pa, pb = progs["a"], progs["b"]
    await b.load(pa, 30)
    await b.load(pb, 40)
    await b.config(0, pa, 30, SYS_HZ / 4, set_base=H.UO(2), set_count=1)
    await b.config(1, pb, 40, SYS_HZ / 4, set_base=H.UO(3), set_count=1)
    await b.start(0b0001)
    await ClockCycles(dut.clk, 40)
    assert (await b.read(H.R_IRQ))[0] == 0x08, "SM0 should be parked on irq 3"
    assert b.uo(2) == 0
    pulses_a = pulses_b = 0
    await b.start(0b0010)
    pa_prev = pb_prev = 0
    for _ in range(3000):
        await RisingEdge(dut.clk)
        va, vb = b.uo(2), b.uo(3)
        pulses_a += va and not pa_prev
        pulses_b += vb and not pb_prev
        pa_prev, pb_prev = va, vb
    assert pulses_a > 5 and abs(pulses_a - pulses_b) <= 1, (pulses_a, pulses_b)


@cocotb.test()
async def test_min_tick_period(dut):
    """CLKDIV 0, 1 and 2 run at the maximum rate of one instruction per 2 clocks
    (a 2-instruction toggle loop has a 4-clock period) on all four SMs at once;
    2.5 clocks per tick averages out exactly."""
    b = await reset(dut)
    p = asm.assemble(""".program t
    .wrap_target
        set pins, 1
        set pins, 0
    .wrap
    """)["t"]
    cases = (((1, 0), {4}), ((0, 0), {4}), ((2, 0), {4}), ((2, 128), {5}), ((3, 0), {6}))
    for div, periods_ok in cases[3:] if GL else cases:
        await b.write(H.R_CTRL, [0])
        for sm in range(4):
            await b.load(p, 8 * sm, sm)
            await b.run(H.sm_config_frames(sm, p, 8 * sm, clkdiv=div, set_base=H.UO(sm), set_count=1))
        await b.start(0b1111)
        for sm in range(4):
            edges, prev = [], b.uo(sm)
            for cyc in range(200):
                await RisingEdge(dut.clk)
                v = b.uo(sm)
                if v and not prev:
                    edges.append(cyc)
                prev = v
            periods = {edges[i + 1] - edges[i] for i in range(len(edges) - 1)}
            assert periods == periods_ok, f"SM{sm} CLKDIV {div}: periods {periods}"


@cocotb.test()
async def test_shared_unit_exact_time(dut):
    """Two SMs share one execute unit on alternate clocks, but time must not show
    it: started together with the same program, all four change their pins and
    sample an input at the same clock, for even, odd and fractional dividers."""
    b = await reset(dut)
    src = """.program t
    .wrap_target
        in pins, 1          ; sample ...
        mov x, isr
        mov isr, null
        mov pins, x [1]     ; ... and show the sample
        set pins, 0
        set pins, 1 [2]
        set pins, 0
    .wrap
    """
    p = asm.assemble(src)["t"]
    for div in ((3, 0), (2, 77)) if GL else ((2, 0), (3, 0), (5, 0), (2, 77), (7, 200)):
        await b.write(H.R_CTRL, [0])
        for sm in range(4):
            await b.load(p, 16 * sm, sm)
            await b.run(H.sm_config_frames(sm, p, 16 * sm, clkdiv=div, set_base=H.UO(sm), set_count=1,
                                           out_base=H.UO(sm), out_count=1, in_base=H.UI(0), in_right=False))
        await b.start(0b1111)
        await ClockCycles(dut.clk, 20)
        seen = set()
        for _ in range(500 if GL else 1500):
            await RisingEdge(dut.clk)
            if random.random() < 0.3:
                b.set_ui(0, random.getrandbits(1))
            v = int(dut.uo_out.value) & 0xF
            seen.add(v)
        assert seen == {0x0, 0xF}, f"CLKDIV {div}: pins differ between SMs: {seen}"


@cocotb.test()
async def test_imem_access(dut):
    """Read back both instruction memories, also while two SMs run from them,
    and load a new program next to a running one without disturbing it."""
    b = await reset(dut)
    words = [[random.getrandbits(32) for _ in range(13)] for _ in range(2)]
    for bank in range(2):
        await b.run(H.load_program_frames(words[bank], 200, 2 * bank))
    p = asm.assemble(""".program t
        set pins, 1 [3]
        set pins, 0 [3]
    """)["t"]
    for sm in (0, 1):
        await b.load(p, 4 * sm, sm)
        await b.run(H.sm_config_frames(sm, p, 4 * sm, clkdiv=(4, 0), set_base=H.UO(sm), set_count=1))
    await b.start(0b0011)
    glitch = []

    async def watch():
        last, n, warm = b.uo(0), 0, 0
        while True:
            await RisingEdge(dut.clk)
            n += 1
            if b.uo(0) != last:
                warm += 1
                if n != 16 and warm > 2:
                    glitch.append(n)
                last, n = b.uo(0), 0

    cocotb.start_soon(watch())
    new = [random.getrandbits(32) for _ in range(9)]
    await b.run(H.load_program_frames(new, 240, 0))
    for bank, addr, want in ((0, 200, words[0]), (1, 200, words[1]), (0, 240, new)):
        await b.write(H.R_IMEM_BANK, [bank])
        await b.write(H.R_IMEM_ADDR, [addr])
        raw = await b.read(H.R_IMEM_DATA, 4 * len(want) - 4)     # one burst
        for i, w in enumerate(want[:-1]):
            got = int.from_bytes(bytes(raw[4 * i:4 * i + 4]), "little")
            assert got == w, f"bank {bank} word {addr + i}: {got:08x} != {w:08x}"
        await b.write(H.R_IMEM_ADDR, [addr + 3])                  # one word
        assert int.from_bytes(bytes(await b.read(H.R_IMEM_DATA, 4)), "little") == want[3]
    assert not glitch, f"running program disturbed: {glitch[:5]}"

