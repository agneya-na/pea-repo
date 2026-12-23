<!---

This file is used to generate our project datasheet. 

-->

## How it works

PEA (Protocol Emulator Array) is a protocol chip whose protocols are software,
including the way bits look on the wire.

Four small programmable state machines, in the spirit of the RP2040 PIO, run the
protocols: they read and write pins, shift data, wait, count and branch. Two of
them share one execute unit and a 256-word SRAM on alternate clocks, without any
effect on their timing. Each has a fractional clock divider and 4-deep TX and RX
FIFOs, and runs up to 25 M instructions per second at 50 MHz. Programs can also
keep data in that memory, such as an Ethernet frame or the samples of a logic analyser.

A line-code engine beside them translates between bits and line symbols with a
table in SRAM. The table can hold any code with up to 128 states: NRZI with bit
stuffing for USB, CAN stuffing, HDLC flags, Manchester, 4B5B, or one you invent. A
Python compiler makes the table from a short function and proves that the receiver
undoes the transmitter. A CRC unit (any polynomial up to 32 bits) works on the
unencoded bits.

The host (the demo board's RP2350, or any microcontroller) loads programs and tables
and moves data through a 4-wire SPI interface. Full details: [ISA.md](ISA.md),
[WRITEUP.md](WRITEUP.md).

Pin numbers used by the state machines: 0-7 = uio[0..7], 8-14 = uo[0..6],
16-20 = ui[0..4] (16-23 can all be read).

Included programs (sw/programs): UART, SPI controller modes 0-3, I2C controller,
WS2812, HDLC, CAN 2.0A node, USB 1.1 low-speed device, 10BASE-T transmit (at a
40 MHz clock), 16-pin logic capture, I2C and SPI target, JTAG controller, PS/2.

## How to test

1. Select the project and give it a 50 MHz clock (any lower clock works too; Ethernet needs 40 MHz).
2. Connect the RP2350 to the host SPI: ui[7] = CS_N, ui[6] = SCK, ui[5] = MOSI,
   uo[7] = MISO (SPI mode 0, SCK at most clk/8, i.e. 6.2 MHz at 50 MHz).
3. Copy `sw/micropython/pea_tt.py` and `pea_programs.py` to the board, then:

```python
pea = PEA(sck=..., mosi=..., miso=..., cs=...)
assert pea.ident() == [0x50, 0x03]
o = pea.load('uart_tx', sm=0)
pea.config(0, 'uart_tx', o, tick_hz=8 * 115200, out_base=UO(0), out_count=1, sideset_base=UO(0))
pea.start(0b0001)
pea.send(0, b'Hello\r\n')         # 115200 8N1 on uo[0]
```

The cocotb testbench in `test/` shows the configuration for every protocol.

## External hardware

None required for UART TX (connect uo[0] to a USB-UART adapter). SPI and I2C
tests need a target device on a Pmod on the uio pins (I2C needs pull-ups and
a 3.3 V device; uio pins are open-drain driven by the I2C program). CAN needs a 3.3 V
transceiver, USB a 1.5 kOhm pull-up on D- and series resistors, PS/2 pull-ups and
a shifter between its 5 V and the chip's 3.3 V, 10BASE-T a line driver and a transformer.


