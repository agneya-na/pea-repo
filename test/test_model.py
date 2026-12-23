# SPDX-License-Identifier: Apache-2.0
"""
Constrained-random programs on all four state machines at once, compared with
the Python reference model (sw/pea/model.py) on every clock. RTL only: it looks
at two internal signals to line up the start.
"""
import os
import random
import sys

import cocotb
from cocotb.triggers import FallingEdge

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "sw"))
import test as base  # noqa: E402
from pea import host as H  # noqa: E402
from pea import model  # noqa: E402

ROUNDS = int(os.environ.get("MODEL_ROUNDS", "12"))
CLOCKS = 1500


def random_word(lo, hi):
    """Any legal instruction except the line-code engine's; jumps stay in range."""
    r = random.random
    op = random.choices(range(8), (4, 1, 4, 4, 2, 5, 1, 5))[0]
    a = random.getrandbits(10)
    ext = 0
    if op == 0:
        t = random.randint(lo, hi)
        a = a & 0x380 | t & 0x3F
        ext = (t >> 6) << 18
        if r() < 0.1:
            a, ext = random.choice((2, 6)) << 7 | t & 0x3F, ext | 1 << 20
    elif op == 1 and r() < 0.1:
        a, ext = a & 0x200 | 6, 1 << 20
    elif op == 2:
        a = random.choice((0, 1, 2, 3, 6, 7)) << 7 | a & 31
    elif op == 3:
        a = random.choice((0, 0, 1, 2, 3, 4, 6)) << 7 | a & 31
    elif op == 5:
        if r() < 0.4:
            a, ext = random.randrange(4), 1 << 21                # memory access at Y
        else:
            a = random.choice((0, 0, 1, 2, 3, 6, 7)) << 7 | random.randrange(3) << 5 | random.randrange(8)
    elif op == 7:
        a = random.choice((0, 0, 1, 2, 4)) << 7 | a & 0x7F
    delay = 0 if r() < 0.6 else random.randrange(6) if r() < 0.95 else random.randrange(60)
    return delay << 24 | ext | op << 15 | random.getrandbits(5) << 10 | a


def random_cfg(lo, hi):
    n = random.randrange(6)
    return dict(
        div_int=random.choice((0, 1, 2, 2, 3, 4, 5, 9)), div_frac=random.choice((0, 0, random.randrange(256))),
        wrap_top=hi, wrap_bottom=random.randint(lo, hi), start=random.randint(lo, hi),
        jmp_pin=random.randrange(24), out_base=random.randrange(32), out_count=random.randrange(17),
        set_base=random.randrange(32), set_count=random.randrange(8), in_base=random.randrange(32),
        ss_base=random.randrange(32), ss_count=n, ss_opt=n < 5 and random.random() < 0.5,
        ss_pindirs=random.random() < 0.3, out_right=random.random() < 0.5, in_right=random.random() < 0.5,
        autopull=random.random() < 0.5, autopush=random.random() < 0.5,
        pull_thresh=random.randrange(32), push_thresh=random.randrange(32))


def cfg_regs(c):
    return [c["div_int"], 0, c["div_frac"], c["wrap_top"], c["wrap_bottom"], c["start"], c["jmp_pin"],
            c["out_base"], c["out_count"], c["set_base"], c["set_count"], c["in_base"], c["ss_base"],
            c["ss_count"] | c["ss_opt"] << 3 | c["ss_pindirs"] << 4,
            c["out_right"] | c["in_right"] << 1 | c["autopull"] << 2 | c["autopush"] << 3 | 3 << 4,
            c["pull_thresh"], c["push_thresh"]]


@cocotb.test(skip=base.GL)
async def test_random_programs(dut):
    """Every output latch bit on every clock, plus the RX FIFOs at the end."""
    b = await base.reset(dut)
    top = dut.user_project
    sram = [m.u_sram.i_SRAM_1P_behavioral_bm_bist.memory for m in (top.u_imem0, top.u_imem1)]
    executed = compared = stores = 0
    for rnd in range(ROUNDS):
        await b.write(H.R_CTRL, [0])             # first of all: programs of the last round may still store
        data = [[random.getrandbits(32) for _ in range(256)] for _ in range(2)]
        for bank in range(2):                    # straight into the SRAM models: SPI would take 90 % of the run
            for addr, v in enumerate(data[bank]):
                sram[bank][addr].value = v
        await b.write(H.R_IRQ, [0xFF])
        imems = [list(d) for d in data]
        code = set()
        cfgs, tx = [], []
        for sm in range(4):
            lo = random.randrange(128, 176) + 64 * (sm & 1)      # 0..127: data
            hi = lo + random.randrange(2, 16)
            words = [random_word(lo, hi) for _ in range(hi - lo + 1)]
            imems[sm >> 1][lo:hi + 1] = words
            code |= {(sm >> 1, k) for k in range(lo, hi + 1)}
            await b.run(H.load_program_frames(words, lo, sm))
            cfgs.append(random_cfg(lo, hi))
            await b.write(H.sm_base(sm), cfg_regs(cfgs[-1]))
        await b.xfer(H.restart_frame(0xF, 0xF))
        for sm in range(4):
            tx.append([random.getrandbits(32) for _ in range(random.randrange(5))])
            if tx[-1]:
                await b.write(H.R_FIFO0 + sm, [v >> s & 0xFF for v in tx[-1] for s in (0, 8, 16, 24)])
        cocotb.start_soon(b.xfer(H.enable_frame(0xF)))
        while int(top.sm_en.value) == 0:
            await FallingEdge(dut.clk)
        for _ in range(4):                       # the first fetch
            await FallingEdge(dut.clk)
        ref = model.Chip(cfgs, imems, int(top.slot.value))
        ref.out, ref.oe = int(top.pin_out_q.value), int(top.pin_oe_q.value)
        ref.line_stat = int(top.ln_stat.value)   # idle, but "CRC ok" may be set
        for sm in range(4):
            ref.sms[sm].tx += tx[sm]
        for t in range(CLOCKS):
            ui, uio = int(top.ui_s2.value), int(top.uio_s2.value)
            n = len(ref.stores)
            want = ref.clock(ui, uio)
            overwritten = any(s in code for s in ref.stores[n:])     # both pairs can store in one clock
            if overwritten:
                break                            # a program overwrote code: not comparable from here
            compared += 1
            await FallingEdge(dut.clk)
            got = int(top.pin_oe_q.value), int(top.pin_out_q.value)
            assert got == want, (f"round {rnd} clock {t}: oe/out {got[0]:02x}/{got[1]:04x}, "
                                 f"model {want[0]:02x}/{want[1]:04x}")
            if random.random() < 0.2:
                b.ui = b.ui & 0xE0 | random.getrandbits(5)
                dut.ui_in.value = b.ui
                b.tb_uio = random.getrandbits(8)
                dut.tb_uio.value = b.tb_uio
        stores += len(ref.stores)
        if overwritten:
            continue
        assert int(top.irq_q.value) == ref.irq, "IRQ flags"
        # now, not later: the programs go on storing until the host stops them
        for bank in range(2):
            got = [int(sram[bank][k].value) for k in range(256)]
            assert got == imems[bank], f"round {rnd} memory {bank}"
        frozen = [list(s.rx) for s in ref.sms]
        await b.write(H.R_CTRL, [0])
        executed += sum(1 for s in ref.sms if s.pc != s.c["start"])
        for sm in range(4):
            n = min(len(frozen[sm]), await b.rx_count(sm))
            raw = await b.read(H.R_FIFO0 + sm, 4 * n) if n else []
            got = [int.from_bytes(bytes(raw[k:k + 4]), "little") for k in range(0, 4 * n, 4)]
            assert got == frozen[sm][:n], f"round {rnd} SM{sm} RX FIFO"
    dut._log.info(f"{ROUNDS} rounds, {compared} clocks compared, {stores} stores, {executed} state machines moved")

