# SPDX-License-Identifier: Apache-2.0
"""The MicroPython driver must send exactly the bytes the tested host library
sends. Plain Python (no simulator):  python test_mpy.py"""
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "sw"), os.path.join(HERE, "..", "sw", "micropython")]
log = []
Pin = type("Pin", (), {"OUT": 1, "init": lambda s, *a, **k: None, "value": lambda s, v=None: None})
SPI = type("SoftSPI", (), {"__init__": lambda s, **k: None, "write_readinto": lambda s, a, b: log.append(list(a))})
sys.modules["machine"] = types.SimpleNamespace(Pin=Pin, SoftSPI=SPI)
import pea_tt  # noqa: E402
from pea import asm, host as H, linecode as L  # noqa: E402

table = L.standard_table()
n = 0
for f in ("uart_tx", "uart_rx", "spi", "i2c", "line", "hdlc", "usb_dev", "can", "eth_tx", "capture",
          "spi_target", "i2c_target", "jtag", "ps2"):
    for name, p in asm.assemble_file(os.path.join(HERE, "..", "sw", "programs", f + ".pea"),
                                     dict(table.names, TXCODE=0, RXCODE=0)).items():
        if name in ("line_tx", "line_rx"):
            continue
        for sm, origin in ((0, 0), (3, 140)):
            log.clear()
            d = pea_tt.PEA(Pin(), Pin(), Pin(), Pin(), sys_hz=50e6)
            d.load(name, sm, origin)
            d.config(sm, name, origin, tick_hz=3e6, out_base=9, set_count=2, autopull=True, fifo_bytes=2)
            ref = H.load_program_frames(p.relocated(origin), origin, sm) + H.sm_config_frames(
                sm, p, origin, clkdiv=H.clkdiv_from(50e6, 3e6), out_base=9, set_count=2, autopull=True, fifo_bytes=2)
            assert log == ref, name
            n += 1
log.clear()
d.load_data(b"12345", 30, 2)
d.read_memory(30, 8, 2)
assert log == H.load_data_frames(b"12345", 30, 2) + H.read_memory_frames(30, 8, 2)
log.clear()
d.line(1.5e6, tx_pin=0, tx_diff=True, rx_pin=0, rx_pair=True, tx_sm=1, rx_sm=2, crc="usb")
assert log == H.line_table_frames(table.words) + H.line_config_frames(
    clkdiv=H.clkdiv_from(50e6, 1.5e6), tx_pin=0, tx_diff=True, rx_pin=0, rx_pair=True, tx_sm=1, rx_sm=2,
    crc=H.CRCS["usb"][0], crc_b=H.CRCS["usb"][1])
print(f"MicroPython driver matches the host library ({n} program loads, line engine)")

