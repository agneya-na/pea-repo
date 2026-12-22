# PEA: a protocol chip whose line codes are loaded, not built in

*Vansh Kasera. Entry for the Jane Street protocol emulator ASIC competition,
Tiny Tapeout, IHP CMOS5L, 8x4 tiles.*

## The idea

A protocol has two halves. One is the conversation: which byte follows which, who
answers, how fast. The other is the line code: how bits look on the wire. USB
inverts the line for every 0 and adds a bit after six 1s. CAN adds one after five
equal bits. Ethernet sends each bit as an edge.

Small programmable engines such as the RP2040's PIO are good at the first half.
They pay for the second in instructions per bit, which runs out quickly at USB or
Ethernet speed. The usual cure is a hardware block with a menu: NRZI, Manchester,
stuffing after n ones. A menu is a guess about the future, and the point of this
chip is to speak protocols nobody guessed.

PEA replaces the menu with a table. Every line code above is a small state machine
that reads bits and writes symbols. The chip has one such machine, up to 128 states,
in SRAM. You describe a code as a Python function of a few lines. A compiler turns
it into a table and proves that the receiver undoes the transmitter for every
possible message.

| line code | states, transmit + receive |
|---|---|
| USB (NRZI, stuffing, finds SYNC) | 16 + 22 |
| CAN | 11 + 11 |
| HDLC (stuffing, finds flags) | 8 + 37 |
| Manchester, 10BASE-T | 1 + 3 |
| Biphase mark (S/PDIF, USB-PD) | 2 + 4 |
| MFM (floppy disks) | 2 + 2 |
| 4B5B (FDDI, 100BASE-X) | 17 + 24 |
| NEC infrared | 1 + 5 |
| a code invented for the test suite | 12 + 24 |

The programs in this repository need 111 states together, so all their codes stay
loaded at once.

## Architecture

Four state machines (SMs) run the conversation. The instruction set follows PIO, with
separate delay and side-set fields, longer delays, 256 instructions per pair of SMs,
and instructions for the line-code engine and its CRC. [ISA.md](ISA.md) has the details.

**Two machines, one execute unit.** In our first version, four copies of the execute
logic took 42 % of the area, and each sat idle every second clock while its next
instruction was fetched. Now two SMs use one execute unit and one single-port SRAM on
alternate clocks. The danger is timing: if a tick falls in the other machine's clock,
its pins would move one clock late. So a late instruction uses the pins as they were at
its tick, and an early one's pin writes wait one clock. Every write reaches the pins the
same number of clocks after its tick. Programs cannot tell that they share.

**The line-code engine** sits beside the SMs. One SM hands it bits and another (or the
same one) takes bits back. The table does stuffing, sync patterns, flags and error
detection, and a CRC unit watches the unencoded bits. The other SMs keep running their
own protocols.

**Programs can be patched while they run.** The host's memory accesses use clocks that no
SM needs. The USB device uses this: when the host assigns an address, the
microcontroller rewrites one `set y, <address>` instruction in the running program.

| area, synthesis only | first version | this version |
|---|---|---|
| standard cells | 464,000 um2 | 395,000 um2 |
| SRAM macros | none | 127,000 um2 |
| instructions | 48 | 512 |
| line codes, CRC | none | yes |

Same library and script for both. The first version was laid out by the Tiny Tapeout flow and
passed timing at 37 MHz in all corners. This version's layout results come from the `gds`
workflow of this repository.

## Protocols

All are programs plus a table. The hardware contains none of them.

| protocol | instructions | checked against |
|---|---|---|
| UART transmit, receive | 4, 9 | decoder and driver at 1 Mbaud, framing error |
| SPI controller, modes 0-3 | 2-3 | peripheral model, full duplex |
| I2C controller | 24 | register device with clock stretching, NACK, repeated start |
| WS2812 LEDs | 2 | pulse widths |
| HDLC with CRC-16 | 10, 12 | reference frames, CRC error |
| CAN 2.0A node, 500 kbit/s | 69 | reference node: acknowledge, CRC error, lost arbitration |
| USB 1.1 low-speed device | 96 | host model: control transfers, NAK, CRC5 and CRC16, turnaround time, host clock off by 1 % |
| 10BASE-T transmit | 26 + 3 | Manchester decoder, preamble, CRC-32 |

### What does not work

- 10BASE-T needs a 40 MHz clock. We sign off at 37 MHz, so it is a simulation result only.
  Transmit only, and minimum-size frames: the host port is slower than Ethernet, so a
  frame has to fit in the FIFOs (it uses all four SMs).
- CAN: no extended frames, no error frames, and no re-alignment while sending. After losing
  arbitration the node does not receive the winner's frame.
- USB: endpoint 0 only. The microcontroller handles descriptors, and a packet that the
  host did not acknowledge must be queued again.
- There is one line-code engine. One protocol at a time can use it for each direction.
- Nothing here has run on an FPGA or in silicon yet.

## How we know it works

[VERIFICATION.md](VERIFICATION.md) lists everything. In short:

- **Protocol tests** drive only the chip's pins. The reference models are written from
  the specifications and never use our tables or compiler.
- **Random programs** on all four SMs are compared with a Python model on every clock.
- **Proofs**, for all inputs and any length of time: the FIFO, the CRC against the textbook
  definition for every polynomial at six widths, and that one SM cannot disturb the other on
  its execute unit.
- **Broken on purpose**: seven bugs planted in the RTL were all caught by the tests, two in
  the proofs' subjects by the proofs, and all 28 flipped outputs in a USB table by the
  code prover.

The process earned its keep. The Ethernet test failed at 40 MHz because starting the
CRC took a place in the transmit queue and tore a two-clock gap into the stream; the
command now marks the next item instead. The random test also found an error, but in the
model.

## Prior art and credits

- The state machines follow the RP2040's PIO.
- [PRISM](https://github.com/kdp1965/ihp-um-janestreet-prism) (Ken Pettit), another entry, also
  loads state machines into a table. There the table is the whole engine and is written in
  Verilog. Here it is only the line code, beside a processor, and comes with a proof.
- The SRAM power-grid step (`librelane_plugin_sram_pdn.py`, `odb_stripes.py`, `src/pdn_cfg.tcl`)
  is from Tiny Tapeout's
  [SRAM example](https://github.com/TinyTapeout/ttihp-cmos5l-sram-example), based on Ken Pettit's
  work, Apache-2.0. The files are unchanged.
- SRAM macros and their simulation models: IHP Open PDK, Apache-2.0.
- Two other entries published what they learned about these macros, which shaped our layout settings:
  [Polyglot](https://github.com/xiuruichen/Jane-Street-ASIC) (macros in one row, density that still
  routes) and [Protocol Emulator](https://github.com/mrnathanhumphrey-droid/protocol-emulator-asic)
  (the IR-drop report cannot handle stripes across a macro). No RTL is taken from any entry.

## Use of AI

The design was developed with Claude (Anthropic). Claude proposed the architecture and wrote
the RTL, the compiler, the programs, the tests, the proofs and the drafts of these documents,
under the author's direction. The author ran the layout flow. For that reason the
checks lean on things that do not depend on trusting the writer: independent reference
models, proofs, and planted bugs.
