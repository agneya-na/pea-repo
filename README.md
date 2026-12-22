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
| 10BASE-T transmit | at 40 MHz; the chip is signed off for 37 MHz |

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

