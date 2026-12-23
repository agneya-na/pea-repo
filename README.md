![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# PEA: Protocol Emulator Array

An open-source protocol emulator ASIC for the Jane Street competition on Tiny Tapeout
(IHP 130 nm CMOS5L, 8x4 tiles). Protocols are programs. **Line codes are programs too**: NRZI,
Manchester, bit stuffing or a code you invent today is a table that you load, compiled from a
few lines of Python and proved to be reversible.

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

## Numbers

The second version went through the whole Tiny Tapeout flow with every check green. This is the third.
Its layout has not run yet, so its column holds synthesis results, targets and *estimates*.

| | second version, **from the layout** | this version |
|---|---|---|
| clock | 37 MHz constraint; 42.7 MHz possible at 1.08 V, 125 °C | 50 MHz constraint; *about 64 MHz possible* |
| longest path, slow corner | 23.4 ns | *15.6 ns* |
| setup slack, slow / typical / fast | +3.58 / +11.59 / +15.07 ns | |
| hold slack, slow / typical / fast | +0.60 / +0.28 / +0.10 ns | |
| instructions per second, each state machine | 18.5 M | 25 M |
| tick to pin | 3 clocks, 81 ns | 3 clocks, 60 ns |
| line symbols | 18.5 M/s | 25 M/s |
| host SPI | 4.6 MHz | 6.2 MHz |
| standard cells after synthesis | 395,000 um² | 406,000 um² |
| flip-flops | 3,518 | 4,040 |
| standard cells in the layout | 32,054 cells, 511,000 um² | |
| SRAM | 3 macros, 20,480 bits, 127,000 um² | the same, now for data too |
| core utilization | 52.8 % | |
| wire | 2.25 m | |
| clock skew | 0.7 ns | |
| power, typical corner, tool estimate | 10.6 mW | |
| antenna, routing DRC, LVS errors | 0 / 0 / 0 | |
| slew / capacitance warnings | 333 / 48 | margins raised to remove them |

The die is 1724 x 711 um (8x4 tiles). Precheck passed 10 of 10, gate-level simulation 16 of 16.

### What was optimized

The layout of the second version showed where the time went: every slow path began at the one bit that
says which of two state machines executes. It selected more than 200 register bits per execute unit through a
tree of buffers that took 6 ns before any work was done.

| step | longest path (estimate) |
|---|---|
| second version (measured: 23.4 ns) | 24.0 ns |
| The state of the two machines rotates through two register sets, so nothing has to be selected. FIFO outputs are registered. | 18.7 ns |
| While a machine waits its turn, its next inputs are prepared: tick, pins, pin rotation, OSR refill. Requests to the line-code engine are registered. | 17.5 ns |
| `x--` knows in advance which bytes are zero, so the borrow does not ripple | 16.3 ns |
| the OUT shifter gets its word already aligned; host access to memory made easier | 16.0 ns |

- **Speed**: a third less delay for 3 % more cell area. No instruction takes longer than before.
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
librelane_plugin_sram_pdn.py, odb_stripes.py    power for the SRAM macros
```

## Credits

The SRAM power-grid step is Tiny Tapeout's, based on Ken Pettit's work, and the SRAM macros and
models are IHP's. See [the write-up](docs/WRITEUP.md#prior-art-and-credits), which also says how AI
was used.

## License

Apache-2.0


