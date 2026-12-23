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

![USB bit stuffing and NRZI from a table](img/line-code.svg)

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

![Block diagram](img/architecture.svg)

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

![Two state machines on one execute unit, clock by clock](img/sharing.svg)

**Waiting is preparation.** The machines trade places every clock: two sets of registers form a ring,
and the execute unit only ever looks at one of them. The other machine's clock is not wasted.
It is spent on working out whether its next instruction is due, what the pins looked like, how they
rotate, whether the OSR needs a new word. In the second version, choosing between the machines took 6 of the 23
ns in the longest path. Now it takes none, and most operands are ready when the clock starts.

**Program memory holds data too.** Programs are short and the memory has 256 words, so a state machine
can load and store words in it. An Ethernet transmitter sends a 948-byte frame from it, and 9
instructions make a logic analyser.

**The line-code engine** sits beside the SMs. One SM hands it bits and another (or the
same one) takes bits back. The table does stuffing, sync patterns, flags and error
detection, and a CRC unit watches the unencoded bits. The other SMs keep running their
own protocols.

**Programs can be patched while they run.** The host's memory accesses use clocks that no
SM needs. The USB device uses this: when the host assigns an address, the
microcontroller rewrites one `set y, <address>` instruction in the running program.

| area, synthesis only | first version | second version |
|---|---|---|
| standard cells | 464,000 um2 | 395,000 um2 |
| SRAM macros | none | 127,000 um2 |
| instructions | 48 | 512 |
| line codes, CRC | none | yes |

Same library and script for both. The first version was laid out by the Tiny Tapeout flow and
passed timing at 37 MHz in all corners, and so was the second.

Third version: 406,000 um2 in the same measure. In the layout its longest path is 17.5 ns against 23.4, and
it meets 50 MHz in all corners (all numbers are in the [README](../README.md#numbers)).

To compare ideas without a three-hour layout run each, we wrote a small timing calculator for the synthesized
netlist. It uses the foundry's slow-corner cell data and a wire load chosen to reproduce the second version's
layout. It ranked the changes well but promised too much for the result: 16.0 ns, and the layout gave 17.5.
The difference is in a few long wires driven by the smallest gates.

### The layout

![Flip-flops by block](img/layout-map.svg)

Nobody told the tools where to put anything but the SRAMs. The two pairs of state machines settled mostly near their own
program memory and the line-code engine around its table.

![Layout render](img/layout.jpg)

### Warnings from the layout

The second version passed every check, with warnings. We went through all of them.

- **39 linter warnings**, all "unused signal": 32 in the empty SRAM shells, 7 ours. All gone.
- **333 slew and 48 capacitance warnings.** The flow repairs these with typical-corner cell data. In the slow
  corner edges are 1.5 times slower, and 294 of the 333 slew warnings appear only there. With the repair
  margins raised to match (`src/config.json`) and less logic on wide nets, 93 and 13 are left. All 93 are
  slow-corner only. Twelve of the 13 are SRAM outputs loaded a little above the macro's 0.064 pF limit. These slow
  edges are part of the timing result, which passes.
- **"Check connectivity failed" on VPWR and VGND.** The check runs before the step that adds the SRAM's power
  stripes, so at that point it is true. The finished layout is connected: the extracted netlist has every supply
  pin of all three macros on VPWR or VGND, and LVS matches.
- **The IR-drop report is off.** We turned it on, and it stopped the flow with 43 "shorted shapes" on VPWR (PSM-0043).
  All 43 are places where a stripe crosses the gap between the SRAM's `VDD!` and `VDDARRAY!` columns. The macro's
  abstract marks this gap as blocked. In the macro's GDS there is no metal in it, so nothing is shorted.
  Two other entries found the same, and one reports that Tiny Tapeout's own SRAM example stops there too with this
  version of LibreLane. `tools/check_sram_power.py` does the check on the real shapes: every
  stripe over the SRAMs touches its own supply and no other metal. We have no figure for the voltage drop.
- **Synchroniser bypass.** Not a warning, but found on the way: with the
  synchroniser bypassed, raw pins went straight into the execute logic. They now pass one flip-flop.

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
| 10BASE-T transmit | 17 | Manchester decoder, preamble, CRC-32 |
| logic capture, 16 pins | 9 | sample distance and values |
| **added after the layout was finished:** | | |
| I2C target | 51 + 5 | controller model: address, repeated START, read past the end, new address while running |
| SPI target, releases MISO | 9 + 5 | controller model, at the same time as the I2C target |
| JTAG controller | 3 | TAP model: IDCODE, instruction scan, BYPASS |
| PS/2, computer and keyboard side | 3, 5 | frame and parity, damaged frame |

The last four are the test we would ask of any protocol emulator. The layout was done and we picked four
that the design had not been made for. All of them run on the unchanged hardware. The I2C target needed a small trick:
START is not a bit, so a second state machine watches for it and tells the first through an internal pin.

### What does not work

- 10BASE-T is transmit only. A frame has to be loaded before it is sent, because the host port is
  slower than Ethernet, and longer ones than 948 bytes do not fit. The chip must run at 40 MHz for it.
- Programs are not protected from stores by a program on the same memory.
- The SPI target fetches its next answer when a byte ends, so the host restarts it between transfers.
  The I2C target does not stretch the clock: it sends 0xFF when it has no answer.
- PS/2 has no host-to-keyboard commands, and there is no program for SWD.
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
- **Broken on purpose**: each bug we planted in the RTL was caught by the tests or, in
  the proofs' subjects, by the proofs, and so were all 28 flipped outputs in a USB table by the
  code prover.

The process earned its keep. The Ethernet test failed at 40 MHz because starting the
CRC took a place in the transmit queue and tore a two-clock gap into the stream; the
command now marks the next item instead. The random test also found an error, but in the
model. And one planted bug escaped at first: a test meant to make two writers collide never did, because
its timing was a multiple of the clock.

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

