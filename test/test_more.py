# SPDX-FileCopyrightText: © 2026 Vansh Kasera
# SPDX-License-Identifier: Apache-2.0
"""
Protocols that were added after the chip's layout was finished. They are programs
only: no hardware was changed for them. The models on the other end of the wires
are written from the specifications.
"""
import os
import random

import cocotb
from cocotb.triggers import Timer, with_timeout

import test as base
from pea import asm
from pea import host as H

PROGS = {}
for _f in ("spi_target", "i2c_target", "jtag", "ps2"):
    PROGS.update(asm.assemble_file(os.path.join(base.HERE, "..", "sw", "programs", _f + ".pea")))


async def rx_words(b, sm, n, size=2):
    raw = await b.read(H.R_FIFO0 + sm, n * size)
    return [int.from_bytes(bytes(raw[i:i + size]), "little") for i in range(0, len(raw), size)]


class I2CController:
    """Bit-banged I2C controller on open-drain lines."""

    def __init__(self, b, scl_hz, sda=4, scl=5):
        self.b, self.sda, self.scl = b, sda, scl
        self.q = round(2.5e8 / scl_hz)          # a quarter period in ns

    async def _w(self):
        await Timer(self.q, unit="ns")

    async def start(self):                      # also a repeated START
        self.b.set_od_low(self.sda, 0)
        await self._w()
        self.b.set_od_low(self.scl, 0)
        await self._w()
        self.b.set_od_low(self.sda, 1)
        await self._w()
        self.b.set_od_low(self.scl, 1)
        await self._w()

    async def stop(self):
        self.b.set_od_low(self.sda, 1)
        await self._w()
        self.b.set_od_low(self.scl, 0)
        await self._w()
        self.b.set_od_low(self.sda, 0)
        await self._w()
        await self._w()

    async def bit(self, v):
        """SCL is low before and after. SDA must be stable while SCL is high."""
        self.b.set_od_low(self.sda, 1 - v)
        await self._w()
        self.b.set_od_low(self.scl, 0)
        await self._w()
        r = self.b.uio_in(self.sda)
        await self._w()
        assert self.b.uio_in(self.sda) == r, "SDA changed while SCL was high"
        self.b.set_od_low(self.scl, 1)
        await self._w()
        return r

    async def write(self, byte):
        for i in range(7, -1, -1):
            await self.bit(byte >> i & 1)
        return await self.bit(1) == 0           # acknowledged

    async def read(self, ack):
        v = 0
        for _ in range(8):
            v = v << 1 | await self.bit(1)
        await self.bit(0 if ack else 1)
        return v


async def spi_controller(b, data, hz, mosi=0, sck=1, cs=2, miso=0):
    """SPI mode 0 on ui[2:0]; MISO is uio[0]."""
    half, got = round(5e8 / hz), []
    b.set_ui(cs, 0)
    await Timer(2 * half, unit="ns")
    for byte in data:
        v = 0
        for i in range(7, -1, -1):
            b.set_ui(mosi, byte >> i & 1)
            await Timer(half, unit="ns")
            v = v << 1 | b.uio_in(miso)
            b.set_ui(sck, 1)
            await Timer(half, unit="ns")
            b.set_ui(sck, 0)
        got.append(v)
    await Timer(2 * half, unit="ns")
    b.set_ui(cs, 1)
    await Timer(2 * half, unit="ns")
    return got


@cocotb.test()
async def test_targets(dut):
    """The chip as an I2C target (SM0, SM1) and an SPI target (SM2, SM3) at the
    same time: addresses, repeated START, reads past the data, NACK, MISO released."""
    b = await base.reset(dut)
    dut.od_mask.value = 0b0011_0000
    b.set_ui(2, 1)                              # CS high
    b.set_uio(0, 0)                             # what is on MISO when nobody drives it
    tgt, sta = PROGS["i2c_target"], PROGS["i2c_start"]
    spi, oe = PROGS["spi_target"], PROGS["spi_target_oe"]
    await b.load(tgt, 0, 0)
    await b.load(sta, len(tgt), 1)
    await b.load(spi, 0, 2)
    await b.load(oe, len(spi), 3)
    i2c_pins = dict(in_base=H.UIO(4), set_base=15, set_count=1)
    await b.config(0, tgt, 0, 12.5e6, jmp_pin=15, out_base=H.UIO(4), out_count=1, sideset_base=H.UIO(4),
                   out_right=False, in_right=False, tx_msb_align=True, fifo_bytes=2, **i2c_pins)
    await b.config(1, sta, len(tgt), 12.5e6, jmp_pin=H.UIO(5), **i2c_pins)
    await b.config(2, spi, 0, 25e6, in_base=H.UI(0), out_base=H.UIO(0), out_count=1, out_right=False,
                   in_right=False, tx_msb_align=True, autopush=True, push_thresh=8)
    await b.config(3, oe, len(spi), 12.5e6, in_base=H.UI(2), set_base=H.UIO(0), set_count=1)
    await b.start(0b1111)

    # --- SPI, alone first
    say = [random.randrange(256) for _ in range(3)]
    await b.write(H.R_FIFO0 + 2, say)
    data = [random.randrange(256) for _ in range(4)]
    assert await spi_controller(b, data, 1.2e6) == say + [0xFF], "SPI answers"
    assert await b.read(H.R_FIFO0 + 2, 4) == data, "SPI bytes received"
    assert not int(dut.uio_oe.value) & 1, "MISO still driven"
    assert (await b.read(H.R_IRQ))[0] == 1 << 2, "end of transfer not reported"
    await b.write(H.R_IRQ, [1 << 2])

    # --- I2C
    c = I2CController(b, 400e3)
    await c.start()
    assert await c.write(0xA0), "address not acknowledged"
    assert await c.write(0x12) and await c.write(0x34), "data not acknowledged"
    await c.stop()
    assert await b.rx_count(0) == 3
    assert await rx_words(b, 0, 3) == [0xFFFE, 0x12, 0x34]

    await c.start()                             # somebody else's address
    assert not await c.write(0xA2), "answered a wrong address"
    assert not await c.write(0xA0), "took data for an address"
    await c.stop()
    assert await b.rx_count(0) == 0

    # write a register number, repeated START, read; SPI traffic at the same time
    reply = [0xC3, 0x5A, 0x00]
    await b.write(H.R_FIFO0, H.i2c_target_tx(reply))
    say = [random.randrange(256) for _ in range(4)]
    await b.write(H.R_FIFO0 + 2, say)
    await b.xfer(H.restart_frame(0b0100))       # fetch the first answer again
    data = [random.randrange(256) for _ in range(4)]
    other = cocotb.start_soon(spi_controller(b, data, 0.4e6))
    await c.start()
    assert await c.write(0xA0) and await c.write(0x07)
    await c.start()
    assert await c.write(0xA1), "read address not acknowledged"
    got = [await c.read(ack=i < 3) for i in range(4)]
    await c.stop()
    assert got == reply + [0xFF], f"read {got}"
    assert await other == say, "SPI beside I2C"
    assert await b.read(H.R_FIFO0 + 2, 4) == data
    assert await rx_words(b, 0, 3) == [0xFFFE, 0x07, 0xFFFF]

    # new address, patched into the running program
    word = asm.assemble(".program t\n .side_set 1 opt pindirs\n set y, 0x23\n")["t"].code[0]
    await b.run(H.load_program_frames([word], tgt.labels["address"], 0))
    await c.start()
    assert not await c.write(0xA0), "still answers the old address"
    await c.start()
    assert await c.write(0x46), "new address not acknowledged"
    await c.stop()
    assert not int(dut.uio_oe.value) & 0b0011_0000, "bus not released"


class Tap:
    """IEEE 1149.1 TAP with a 4-bit instruction register, IDCODE and BYPASS."""
    NEXT = {"reset": ("idle", "reset"), "idle": ("idle", "seldr"),
            "seldr": ("capdr", "selir"), "capdr": ("shdr", "ex1dr"), "shdr": ("shdr", "ex1dr"),
            "ex1dr": ("padr", "updr"), "padr": ("padr", "ex2dr"), "ex2dr": ("shdr", "updr"),
            "updr": ("idle", "seldr"),
            "selir": ("capir", "reset"), "capir": ("shir", "ex1ir"), "shir": ("shir", "ex1ir"),
            "ex1ir": ("pair", "upir"), "pair": ("pair", "ex2ir"), "ex2ir": ("shir", "upir"),
            "upir": ("idle", "seldr")}
    IDCODE, BYPASS = 0b0001, 0b1111

    def __init__(self, b, idcode, tdi=0, tms=1, tck=2, tdo=3):
        self.b, self.idcode, self.pins = b, idcode, (tdi, tms, tck, tdo)
        self.state, self.ir, self.sh, self.n = "idle", self.BYPASS, 0, 1
        self.updates = []

    async def run(self):
        tdi, tms, tck, tdo = self.pins
        last = 0
        while True:
            await base.RisingEdge(self.b.dut.clk)
            now = self.b.uio_out(tck)
            if now and not last:
                if self.state in ("shdr", "shir"):
                    self.sh = self.sh >> 1 | self.b.uio_out(tdi) << self.n - 1
                elif self.state == "capdr":
                    self.sh, self.n = (self.idcode, 32) if self.ir == self.IDCODE else (0, 1)
                elif self.state == "capir":
                    self.sh, self.n = 0b0101, 4
                self.state = self.NEXT[self.state][self.b.uio_out(tms)]
                if self.state == "reset":
                    self.ir = self.IDCODE
            elif last and not now:
                if self.state == "upir":
                    self.ir = self.sh
                    self.updates.append(self.sh)
                self.b.set_uio(tdo, self.sh & 1 if self.state in ("shdr", "shir") else 1)
            last = now


@cocotb.test()
async def test_jtag(dut):
    """JTAG controller at 5 MHz: reset, read IDCODE, load an instruction, BYPASS."""
    b = await base.reset(dut)
    idcode = random.getrandbits(31) << 1 | 1
    tap = Tap(b, idcode)
    cocotb.start_soon(tap.run())
    p = PROGS["jtag"]
    await b.load(p, 0, 0)
    await b.config(0, p, 0, 4 * 5e6, out_base=H.UIO(0), out_count=2, sideset_base=H.UIO(2), in_base=H.UIO(3),
                   autopull=True, autopush=True, pull_thresh=16, push_thresh=8, fifo_bytes=2, rx_msb_align=True)
    await b.write(H.R_OE_SET, [0b0111])
    await b.start(0b0001)

    async def shift(tms, tdi):
        tx, bits = H.jtag_shift(tms, tdi), []
        for k in range(0, len(tx), 2):
            await b.write(H.R_FIFO0, tx[k:k + 2])
            await b.wait_rx(0, 1)
            v = (await rx_words(b, 0, 1))[0] >> 8               # words of 2 bytes, TDO in the upper
            bits += [v >> i & 1 for i in range(8)]
        return bits[:len(tms)]

    val = lambda bits: sum(x << i for i, x in enumerate(bits))
    await shift([1] * 5 + [0], [0] * 6)                             # reset, then idle (+2)
    got = await shift([1, 0, 0] + [0] * 31 + [1, 1, 0], [0] * 37)   # DR scan of 32 bits
    assert val(got[3:35]) == idcode, f"IDCODE {val(got[3:35]):08x}, not {idcode:08x}"
    got = await shift([1, 1, 0, 0] + [0] * 3 + [1, 1, 0], [0] * 4 + [1] * 4 + [0] * 2)
    assert val(got[4:8]) == 0b0101 and tap.updates == [Tap.BYPASS], "instruction scan"
    msg = [random.randrange(2) for _ in range(20)]
    got = await shift([1, 0, 0] + [0] * 20 + [1, 1, 0], [0] * 3 + msg + [0] * 3)
    assert got[3:24] == [0] + msg, "BYPASS delays by one bit"


@cocotb.test()
async def test_ps2(dut):
    """PS/2 receive from a keyboard model, a damaged frame, and being the keyboard."""
    b = await base.reset(dut)
    dut.od_mask.value = 0b0000_1111
    rx, tx = PROGS["ps2_rx"], PROGS["ps2_tx"]
    await b.load(rx, 0, 0)
    await b.load(tx, 20, 1)
    fast = 1 if not base.GL else 8                  # gate level: CLK of 100 kHz
    await b.config(0, rx, 0, 1e6, in_base=H.UIO(0), autopush=True, push_thresh=11, fifo_bytes=2, rx_msb_align=True)
    await b.config(1, tx, 20, 4 * 12.5e3 * fast, out_base=H.UIO(2), out_count=1, sideset_base=H.UIO(3), fifo_bytes=2)
    await b.start(0b0011)
    half = 40 // fast

    async def key(byte, parity_error=0):
        bits = [0] + [byte >> i & 1 for i in range(8)] + [1 ^ bin(byte).count("1") & 1 ^ parity_error, 1]
        for x in bits:
            b.set_od_low(0, 1 - x)
            await Timer(half // 2, unit="us")
            b.set_od_low(1, 1)
            await Timer(half, unit="us")
            b.set_od_low(1, 0)
            await Timer(half - half // 2, unit="us")

    await key(0x1C)
    await key(0xF0, parity_error=1)
    got = [H.ps2_decode(w) for w in await rx_words(b, 0, 2)]
    assert got == [0x1C, None], got

    async def computer(n):
        out, last = [], 1
        while len(out) < 11 * n:
            await base.RisingEdge(dut.clk)
            now = b.uio_in(3)
            if last and not now:
                out.append(b.uio_in(2))
            last = now
        return [out[i:i + 11] for i in range(0, len(out), 11)]

    m = cocotb.start_soon(computer(2))
    for byte in (0x5A, 0x07):
        await b.write(H.R_FIFO0 + 1, list(H.ps2_encode(byte).to_bytes(2, "little")))
    frames = await with_timeout(m, 3000, "us")
    for f, byte in zip(frames, (0x5A, 0x07)):
        assert f[0] == 0 and f[10] == 1 and sum(f[1:10]) % 2 == 1, f"frame {f}"
        assert sum(x << i for i, x in enumerate(f[1:9])) == byte
