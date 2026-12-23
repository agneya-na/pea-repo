# Verification

The tests treat the chip as a black box: they use the host SPI pins, the same frame
builders (`sw/pea/host.py`) and the same programs (`sw/programs`) as real firmware. They run at
the 50 MHz target clock, except Ethernet, which needs 40 MHz.

```sh
cd test && make                      # everything on the RTL
cd test && make GATES=yes            # on the netlist (the gds workflow does this)
cd test && python test_mpy.py        # MicroPython driver = host library
cd formal && ./run.sh                # proofs (pip install yowasp-yosys z3-solver)
cd sw && python -m pea.linecode      # line codes: sizes and proofs
```

## Simulation

| test | covers |
|------|--------|
| `test_registers` | ID, configuration read-back on all SMs, host pin control |
| `test_uart_tx`, `test_uart_tx_115200`, `test_uart_rx` | 1 Mbaud, fractional divider, framing error; transmit at 115200 too |
| `test_spi_modes` | modes 0-3 on SM0-SM3, full duplex, random data |
| `test_i2c`, `test_i2c_100k` | 400 and 100 kHz: write, repeated-start read, NACK, clock stretching |
| `test_chain_bridge` | UART receiver chained into a UART transmitter, no host traffic |
| `test_chain_and_host` | the host and a chained SM write one FIFO, also in the same clock |
| `test_irq_handshake` | IRQ set, wait, clear between SMs and host |
| `test_min_tick_period` | one instruction per 2 clocks on all four SMs at once; 2.5 clocks averages exactly |
| `test_shared_unit_exact_time` | SMs that share an execute unit sample and drive pins at the same clock |
| `test_imem_access` | program read-back in bursts and loading next to a running program |
| `test_any_line_code` | seven line codes, one invented for the test: symbols against direct formulas, and back |
| `test_ws2812` | pulse widths |
| `test_hdlc` | frames both ways, stuffing across the flag boundary, CRC error |
| `test_usb_device` | host model written from the USB 1.1 specification: SET_ADDRESS, GET_DESCRIPTOR, NAK, old address ignored, damaged packet ignored, payloads of 0-8 bytes, turnaround time, host clock 1 % off |
| `test_can_node` | reference node: receive and acknowledge, CRC error, transmit with and without acknowledge, lost arbitration and retry |
| `test_ethernet_tx` | shortest frame and a 948-byte one from chip memory: preamble, Manchester, CRC-32 against zlib, end-of-frame pulse, with a UART running on another SM |
| `test_capture` | 460 samples of the pins, exactly 8 clocks apart, while the sibling runs from the same memory |
| `test_targets` | the chip as I2C target and SPI target at the same time, against controller models: wrong address, repeated START, reads past the data, address changed while running, lines released |
| `test_jtag` | IDCODE, instruction scan and BYPASS on a TAP model at 5 MHz |
| `test_ps2` | frames in both directions, a parity error |
| `test_random_programs` | random legal programs and configurations on all four SMs, every output latch bit compared with `sw/pea/model.py` on every clock, RX FIFOs, IRQ flags and both memories at the end (RTL only) |

`MODEL_ROUNDS=40 make COCOTB_TEST_MODULES=test_model` runs a longer random comparison.
Eight runs of 14 rounds with different seeds (164,576 clocks, 2,328 memory stores) agree with this version of the RTL.
Every run in GitHub's `test` workflow takes a new seed.

The random programs do not include line-engine instructions. The engine is covered by its
own tests.

## Proofs

`formal/run.sh`, k-induction with yosys-smtbmc and z3, so the results hold for any length of time:

| proof | statement |
|---|---|
| `fifo` | words come out once and in order; level, full and empty are right |
| `crc5` ... `crc32` | for every polynomial of that width and every input, the CRC unit is the mirror image of the textbook MSB-first register (widths 5, 8, 15, 16, 24, 32) |
| `isolation` | nothing one SM does or is configured to do changes the behaviour of its sibling, clock for clock (IRQ flags are treated as inputs; stores into the sibling's program are the program's own business) |

`pea/linecode.py` proves a different kind of statement: a decoder returns exactly the encoder's
input for every message. It says nothing about agreement with a standard. The simulation
tests do that, with models that do not use the tables.

## Planted bugs

Each of these was put into the RTL alone and caught:

| bug | caught by |
|---|---|
| a late tick samples the pins one clock late | exact time, random programs |
| the next instruction is not fetched at 2 clocks per tick | minimum period, random programs |
| the next instruction is not fetched after a delay of 1 | random programs |
| a memory access takes one tick | capture, random programs |
| the borrow of `x--` or `y--` stops at bit 24 | random programs |
| a host word is lost if a chained word arrives in the same clock | chain and host |
| the sibling's tick leaks into the shared unit | `isolation` |

These were planted in the second version, in parts that have changed little since:

| bug | caught by |
|---|---|
| the receiver never repeats a symbol | HDLC |
| no arbitration | CAN |
| a host write ignores instruction fetches | memory access, USB |
| the receiver does not re-align on edges | line codes, HDLC, USB |
| the CRC register rotates instead of shifting | `crc*` |

## SRAM power

`tools/check_sram_power.py` reads the finished GDS and DEF. All 49 VPWR and 49 VGND stripes over the three
macros touch their own supply columns and no other metal. With the two nets swapped, it reports errors
on every macro.

## Not verified

- No FPGA or silicon test yet.
- The line-code engine's RTL has no formal proof, only simulation.

