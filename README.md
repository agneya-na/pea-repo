![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# PEA: Protocol Emulator Array

An open-source protocol emulator ASIC for the Jane Street competition on Tiny Tapeout
(IHP 130 nm CMOS5L, 8x4 tiles). Protocols are programs. **Line codes are programs too**: NRZI,
Manchester, bit stuffing or a code you invent today is a table that you load, compiled from a
few lines of Python and proved to be reversible.

![USB bit stuffing and NRZI from a table](docs/img/line-code.svg)

- [Write-up](docs/WRITEUP.md): the idea, the architecture, what works and what does not
- [Architecture, ISA and register map](docs/ISA.md), with a guide to writing a line code
- [Verification](docs/VERIFICATION.md)
- [Datasheet page](docs/info.md)

| running on the chip in simulation | |
|---|---|
| UART, SPI modes 0-3, I2C | the basics |
| USB 1.1 low-speed device, CAN 2.0A node, HDLC | with the line-code engine and CRC |
| WS2812 | LEDs |
| 10BASE-T transmit | frames up to 948 bytes from one state machine, at a 40 MHz clock |
| Logic capture | 16 pins, 460 samples, one every 8 clocks |
| I2C target, SPI target, JTAG, PS/2 | added after the layout was finished, as programs only |

## Numbers

All values come from finished layouts of the Tiny Tapeout flow, unless marked otherwise.

| | second version | this version |
|---|---|---|
| clock constraint, met in all corners | 37 MHz | **50 MHz** |
| highest clock at 1.08 V, 125 °C | 42.7 MHz | **57.2 MHz** |
| longest path, slow corner | 23.4 ns | **17.5 ns** |
| setup slack, slow / typical / fast | +3.58 / +11.59 / +15.07 ns | +2.52 / +9.05 / +12.70 ns |
| hold slack, slow / typical / fast | +0.60 / +0.28 / +0.10 ns | +0.60 / +0.26 / +0.04 ns |
| instructions per second, each state machine | 18.5 M | 25 M |
| tick to pin | 3 clocks, 81 ns | 3 clocks, 60 ns |
| line symbols | 18.5 M/s | 25 M/s |
| host SPI | 4.6 MHz | 6.2 MHz |
| standard cells | 32,054, 511,000 um² | 32,049, 535,000 um² |
| flip-flops | 3,518 | 4,026 |
| SRAM | 3 macros, 20,480 bits, 127,000 um² | the same, now for data too |
| core utilization | 52.8 % | 54.8 % |
| wire | 2.25 m | 2.20 m |
| clock skew | 0.67 ns | 0.61 ns |
| power at the constraint clock, tool estimate | 10.6 mW | 17.0 mW |
| antenna, routing DRC, LVS errors | 0 / 0 / 0 | 0 / 0 / 0 |
| linter warnings | 39 | 0 |
| slew / capacitance warnings | 333 / 48 | 93 / 13 |

The slacks include 0.25 ns of clock uncertainty. The die is 1724 x 711 um (8x4 tiles).

### What was optimized

The layout of the second version showed where the time went: every slow path began at the one bit that
says which of two state machines executes. It selected more than 200 register bits per execute unit through a
tree of buffers that took 6 ns before any work was done.

| step | longest path, estimated before layout |
|---|---|
| second version (layout: 23.4 ns) | 24.0 ns |
| The state of the two machines rotates through two register sets, so nothing has to be selected. FIFO outputs are registered. | 18.7 ns |
| While a machine waits its turn, its next inputs are prepared: tick, pins, pin rotation, OSR refill. Requests to the line-code engine are registered. | 17.5 ns |
| `x--` knows in advance which bytes are zero, so the borrow does not ripple | 16.3 ns |
| the OUT shifter gets its word already aligned; host access to memory made easier (layout: 17.5 ns) | 16.0 ns |

- **Speed**: a quarter less delay in the layout, for 5 % more cell area. No instruction takes longer than before.
- **Price**: more power, 0.34 instead of 0.29 mW per MHz. The likely reason: the state registers now move every clock.
- **Memory**: the unused part of the program memory now holds data (`mov osr, mem[y++]`,
  `mov mem[y++], isr`). An Ethernet frame used to take all four state machines and stopped at 60 bytes. It
  now takes one, up to 948 bytes.
- **Delay seen by programs**: still exactly 3 clocks from tick to pin, and a clock is shorter.
- **Warnings**: the linter reported 39, now none. How the others were handled is in
  [the write-up](docs/WRITEUP.md#warnings-from-the-layout).

## Quick start

```sh
pip install -r test/requirements.txt        # and Icarus Verilog
cd test && make                             # all tests on the RTL
cd sw && python -m pea.linecode             # line codes: table sizes and proofs
cd sw && python -m pea.asm programs/uart_tx.pea
cd formal && ./run.sh                       # proofs: pip install yowasp-yosys z3-solver

# after editing a program or a line code
cd sw && python -m pea.export_mpy programs/*.pea > micropython/pea_programs.py
```

## Repository layout

```
src/              RTL (Verilog 2005)
  project.v         top: host registers, pin latches, IRQs
  pe_pair.v         two state machines on one execute unit
  pe_smio.v         configuration, FIFOs and host port of one state machine
  pe_imem.v         instruction memory (SRAM)
  pe_line.v         line-code engine
  pe_crc.v          CRC
  pe_spi_slave.v    host interface
  pe_fifo.v
  sram_bb.v         SRAM black boxes
  config.json, pdn_cfg.tcl     layout
sw/pea/           assembler, line-code compiler, host library, reference model
sw/programs/      the protocols
sw/micropython/   demo-board driver and generated tables
test/             cocotb tests
formal/           proofs
tools/            check of the SRAM power on the finished layout
librelane_plugin_sram_pdn.py, odb_stripes.py    power for the SRAM macros
```

## Credits

The SRAM power-grid step is Tiny Tapeout's, based on Ken Pettit's work, and the SRAM macros and
models are IHP's. See [the write-up](docs/WRITEUP.md#prior-art-and-credits), which also says how AI
was used.

## License

Apache-2.0


