# PEA architecture, instruction set and register map

## Block diagram

```
              host SPI (ui7 CS_N, ui6 SCK, ui5 MOSI, uo7 MISO)
                                 |
                       SPI slave + registers -----------------------+
                       |          |            |                    |
              +--------v---+  +---v--------+  +v-----------------+  |
              | SRAM 256x32|  | SRAM 256x32|  | SRAM 256x16      |  |
              | programs   |  | programs   |  | line-code table  |  |
              +--------+---+  +---+--------+  +--------+---------+  |
                       |          |                    |            |
              +--------v---+  +---v--------+  +--------v---------+  |
              | execute 0  |  | execute 1  |  | line-code engine |  |
              | SM0 | SM1  |  | SM2 | SM3  |<-> TX | RX | CRC    |  |
              +--------+---+  +---+--------+  +--------+---------+  |
   per SM: TX FIFO 4x32,|          |                    |            |
   RX FIFO 4x32, divider|          |                    |            |
              +---------v----------v--------------------v------------v+
              | pin latches: engine > SM3 > SM2 > SM1 > SM0 > host    |
              +-------------------------------------------------------+
   pin numbers: 0..7 uio (in/out/dir)   8..14 uo[0..6]   15 internal latch
                16..23 ui               24..31 read as 0
```

8 IRQ flags are shared by all state machines (SMs) and the host. Any SM can
*chain*: push into the next SM's TX FIFO instead of its own RX FIFO.

## Time

An SM executes one instruction per *tick*. A 16.8-bit fractional divider makes
the ticks (`CLKDIV_INT + CLKDIV_FRAC/256` system clocks each, minimum 2).

An instruction needs one clock to be fetched from SRAM and one to execute, so
one SRAM and one execute unit serve two SMs on alternate clocks. This does not
show in the timing:

- A tick that falls in the sibling's clock executes one clock later, but it uses
  the pins as they were at the tick.
- Every pin write (OUT, SET, MOV, side-set) reaches the output latch exactly 3
  clocks after its tick, early or late slot alike.
- Neither SM can delay the other, whatever it runs (`formal/isolation.v`).

While one machine executes, the other waits, and the chip uses that clock to prepare its next
instruction: whether it is due, the input pins and their rotation, a fresh OSR word, the zero
flags of X and Y. That is why sharing makes the chip faster and not slower.

Only FIFO and IRQ accesses can be one clock apart for that reason. Inputs go
through 2-flop synchronisers; `CTRL[4]` takes the first flop's output, one clock earlier.

The host reads and writes program memory in clocks that no SM needs. Two SMs on the same memory
that both run at 2 clocks per tick without delays leave none; stop one of them first.

### What is different from RP2040 PIO

| | PIO | PEA |
|---|---|---|
| line codes, bit stuffing | in program code | a loadable table (see below), any code with up to 128 states |
| CRC | none | any polynomial up to 32 bits, on the unencoded bits |
| program memory | 32 words for 4 SMs | 256 words for each pair of SMs, also usable for data |
| delay | 0-31, shares its bits with side-set | 0-255, separate field |
| execute hardware | one per SM | one per two SMs, same timing |
| SET immediate | 5 bit | 7 bit |
| FIFO to FIFO | through the CPU | chaining |
| host access | on-chip bus | 4-wire SPI; programs can be patched while running |

## Instruction encoding (32 bit)

```
 31      24 23 22 21 20 19     18 17   15 14     10 9                    0
+----------+-----+--+--+---------+-------+---------+----------------------+
|  delay   |  0  |M |LS| jmp[7:6]|  op   | side-set|      arguments       |
+----------+-----+--+--+---------+-------+---------+----------------------+
```

`delay`: ticks to wait after the instruction. `side-set`: SIDESET_COUNT value
bits, and above them the enable bit if `opt` is set. Side-set takes effect when
the instruction issues, even if it stalls, and wins over the instruction's own
pin writes. `LS` selects a line-engine status bit as the condition of JMP or WAIT. `M` turns a MOV into a memory access.

| op | mnemonic | arguments [9:0] |
|----|----------|-----------------|
| 000 | `jmp cond, addr` | [9:7] cond: 0 always, 1 `!x`, 2 `x--`, 3 `!y`, 4 `y--`, 5 `x!=y`, 6 `pin` (JMP_PIN), 7 `!osre`; with LS: status bit [9:7]; address = {[19:18], [5:0]} |
| 001 | `wait pol src idx` | [9] polarity; [8:7] src: 0 `gpio` (absolute), 1 `pin` (IN_BASE relative), 2 `irq`, 3 `jmppin`; [4:0] index. `wait 1 irq n` clears the flag. With LS: `wait pol line <status>`, status bit [2:0] |
| 010 | `in src, n` | [9:7] src: 0 pins, 1 x, 2 y, 3 null, 4 `line` (at most 8 bits), 6 isr, 7 osr; [4:0] bit count (0 = 32) |
| 011 | `out dst, n` | [9:7] dst: 0 pins, 1 x, 2 y, 3 null, 4 pindirs, 5 pc, 6 isr, 7 `line`; [4:0] bit count |
| 100 | `push` / `pull` | [9] 0 push / 1 pull; [8] iffull / ifempty; [7] block |
| 101 | `mov dst, op src` | [9:7] dst: 0 pins, 1 x, 2 y, 3 pindirs, 5 pc, 6 isr, 7 osr; [6:5] op: 0 none, 1 invert `!`, 2 bit-reverse `::`; [2:0] src: 0 pins, 1 x, 2 y, 3 null, 4 `line` (status bits), 5 status (all ones when TX FIFO empty), 6 isr, 7 osr |
| 101, M | `mov osr, mem[y]` / `mov mem[y], isr` | [0] 0 load, 1 store; [1] increment Y afterwards (`mem[y++]`) |
| 110 | `irq [wait\|clear] n` | [6] clear; [5] wait (set, then stall until cleared); [2:0] flag |
| 111 | `set dst, imm7` | [9:7] dst: 0 pins, 1 x, 2 y, 4 pindirs, 5 `txcode`, 6 `rxcode`, 7 line command; [6:0] value |

`nop` assembles to `mov y, y`.

### Data in program memory

`mem[y]` is word Y[7:0] of the 256-word memory that the two SMs of a pair run from. A load fills
the OSR (shift count 0), a store writes the ISR and clears it. Both take two ticks plus the delay.
`mem[y++]` wraps within the 256 words and leaves Y[31:8] alone. Nothing protects programs: a store into
code changes it, the sibling's code as well.

This is how one SM sends a 948-byte Ethernet frame (`eth_tx.pea`) or records 460 samples of 16
pins (`capture.pea`) without the host keeping up.

Shifting follows PIO: OUT shifts the OSR right (LSB first) or left (MSB
first); IN shifts new bits in from the left (shift right) or from the right
(shift left). With autopull the OSR is refilled when an `out` finds it empty
(shift count >= PULL_THRESH), stalling if the TX FIFO is empty. With autopush
the ISR is pushed as soon as its count reaches PUSH_THRESH, stalling if the RX
FIFO is full. A non-blocking `pull` on an empty FIFO copies X into the OSR.

## Line-code engine

The engine turns bits into line symbols and back with a table in SRAM. It knows
no line code by itself. One SM owns its transmit side and one its receive side
(`LINE_OWN`; it can be the same one); the others run on independently.

A table entry `{state[6:0], bit}` holds 16 bits:

| bits | field |
|------|-------|
| 6:0 | next state |
| 10:7 | output symbols, bit 7 first |
| 13:11 | how many: 0..4 |
| 14 | consume. 0: insert the symbols and look at the same bit again (bit stuffing, sync patterns, long groups) |
| 15 | flag: end of frame or code violation; stops the receiver |

**Transmit.** `out line, n` queues n bits. The table is stepped for each bit and
its symbols go out at the symbol rate (`LDIV`), without gaps as long as the
queue is fed. When the bits run out, the table still inserts what it owes.
`set txcode, s` continues in table state s, in order with the bits.

**Receive.** `set rxcode, s` arms the receiver. The first edge starts the symbol
timer, and later edges re-align it, so symbols are sampled in their middle. `in
line, n` waits for n decoded bits. After a flagged entry (or both lines equal, with
`rx_pair`) the *event* is set and `in line` no longer waits: test it with `jmp
levent`.

**CRC.** Runs on the unencoded bits. `line crctx` starts it with the next bits sent,
`line crcsend` sends the result, `line crcrx` starts it on the received bits. After a good
frame including its CRC, `crcok` is true. A second, 8-bit bank (`_b` commands) serves
protocols with a separate header CRC.

| status (JMP / WAIT name) | bit | meaning |
|---|---|---|
| `levent` | 0 | end of frame or code violation |
| `lost` | 1 | arbitration lost: we sent 1, the line was 0; queued bits are dropped until `line clear` |
| `crcok` | 2 | CRC state equals the expected residue |
| `txbusy` | 3 | bits or symbols still going out |
| `rxon` | 4 | receiver armed |
| `rxbit` | 5 | at least one decoded bit waiting |
| `txfifo_empty` | 6 | this SM's TX FIFO is empty |
| `rxovf` | 7 | decoded bits were lost |

| command | code | |
|---|---|---|
| `line crcsend` | 0x40 | queued in order |
| `line crctx`, `crctx_b` | 0x60, 0x62 | starts the CRC with the next queued item |
| `line crcrx`, `crcrx_b` | 0x01, 0x03 | at once |
| `line clear` | 0x04 | clear event, lost, overflow |
| `line rxoff`, `txabort` | 0x08, 0x10 | stop the receiver / transmitter |

Limits: symbol period at least 2 clocks; receiving needs a few clocks per symbol
(tested down to 24); arbitration compares in the middle of the symbol and needs
at least 12 clocks per symbol. Queue items shorter than about 4 bits can leave gaps
above 5 M symbols/s.

### Writing a line code

A code is a Python function from (state, bit) to (next state, symbols). This one
is differential Manchester:

```python
from pea import linecode as L

def tx(level, bit):                      # a transition in the middle of every bit,
    a = level if bit else level ^ 1      # and one at the start of a 0
    return L.enc(a ^ 1, a, a ^ 1)        # next state, then the symbols

def rx(s, y):
    if s[0] == 0:
        return L.dec((1, s[1], y))
    return L.dec((0, y), int(s[2] == s[1]), end=y == s[2])   # no mid-bit transition: error

TX = L.Machine(tx, {"start": 0})
RX = L.Machine(rx, {"start": (0, 0)})
print(len(TX), len(RX), L.prove(TX, RX, "start", "start"))
table = L.LineTable().add(TX, MY_TX="start").add(RX, MY_RX="start")
```

`Machine` finds the reachable states and merges equivalent ones. `prove` walks
every reachable combination of encoder, decoder and bits in flight, so `True` holds
for every message of any length. `table.words` goes to the chip and `table.names`
to the assembler, for `set txcode, MY_TX`.

## Host interface

SPI mode 0, MSB first, SCK <= clk/8 (6.2 MHz at 50 MHz; 5 MHz recommended).

```
write:  CS low, 0x02, ADDR, DATA0, DATA1, ...  CS high
read :  CS low, 0x03, ADDR, dummy, dummy, ...  CS high   (MISO carries the data
                                                          during the dummy bytes)
```

The address increments after each data byte except on the port registers
(`IMEM_DATA`, `FIFOn`), so a burst streams a whole program or a whole message.
Raising CS realigns all byte counters.

### Global registers

| addr | name | access | description |
|------|------|--------|-------------|
| 0x00 | ID | R | 0x50 |
| 0x01 | VERSION | R | 0x03 |
| 0x02 | CTRL | RW | [3:0] SM enable, [4] one input flop instead of two |
| 0x03 | RESTART | W | [3:0] restart SMn (PC = START_PC, X/Y/ISR/OSR cleared), [7:4] clear SMn FIFOs |
| 0x04 | IRQ | R / W1C | the 8 shared IRQ flags |
| 0x05 | IRQ_FORCE | W1S | set IRQ flags |
| 0x06 | FIFO_STAT | R | [3:0] TX full, [7:4] RX not empty |
| 0x07 | FIFO_STAT2 | R | [3:0] TX empty, [7:4] RX full |
| 0x08 | IMEM_ADDR | RW | write pointer 0..255 in the selected bank; writing it also reads that word |
| 0x09 | IMEM_DATA | RW | 4 bytes per word, LSB first, pointer increments. After writing IMEM_ADDR, a burst reads any number of words |
| 0x0A | PIN_SET_LO | W1S / R | pin latches 0..7 (uio); read = latch |
| 0x0B | PIN_CLR_LO | W1C / R | read = synchronised uio inputs |
| 0x0C | PIN_SET_HI | W1S / R | pin latches 8..15 (uo[6:0]) |
| 0x0D | PIN_CLR_HI | W1C / R | read = synchronised ui inputs |
| 0x0E | OE_SET | W1S / R | uio output enables |
| 0x0F | OE_CLR | W1C | |
| 0x10-0x13 | FIFO0..3 | W: TX / R: RX | byte port of SMn; FIFO_BYTES bytes per word, LSB first |
| 0x14 | IMEM_BANK | RW | 0: SM0 and SM1, 1: SM2 and SM3 |
| 0x15 | LT_ADDR | RW | line-code table entry {state, bit} |
| 0x16 | LT_DATA | W | 2 bytes per entry, LSB first, address increments |
| 0x17-0x19 | LDIV | RW | symbol period: INT low, INT high, FRAC |
| 0x1A | LINE_TX | RW | [3:0] pin, [5] inverted copy on pin + 1, [6] open drain |
| 0x1B | LINE_RX | RW | [4:0] pin, [5] pin = pin + 1 is an event (USB SE0), [6] re-align on edges |
| 0x1C | LINE_OWN | RW | [1:0] SM that transmits, [3:2] SM that receives, [4] arbitration |
| 0x1E | LINE_CRC | W | 12 bytes: polynomial A, residue A (4 each), {invert, ones, width} A, polynomial B, residue B, {invert, ones, width} B. Constants are bit-reversed, see `host.Crc` |
| 0x1F | LINE_STAT | R | the status bits above |

### Per state machine (base 0x20, 0x40, 0x60, 0x80)

| off | name | reset | description |
|-----|------|-------|-------------|
| 0x00/0x01 | CLKDIV_INT | 1 | integer part; values below 2 behave like 2 |
| 0x02 | CLKDIV_FRAC | 0 | fraction / 256 |
| 0x03 | WRAP_TOP | 255 | after executing this address go to WRAP_BOTTOM |
| 0x04 | WRAP_BOTTOM | 0 | |
| 0x05 | START_PC | 0 | PC after restart |
| 0x06 | JMP_PIN | 0 | pin for `jmp pin` / `wait jmppin` |
| 0x07 | OUT_BASE | 0 | first pin for `out/mov pins/pindirs` |
| 0x08 | OUT_COUNT | 0 | 0..16 |
| 0x09 | SET_BASE | 0 | |
| 0x0A | SET_COUNT | 0 | 0..7 |
| 0x0B | IN_BASE | 0 | pin mapped to bit 0 of `in pins` |
| 0x0C | SIDESET_BASE | 0 | |
| 0x0D | SIDESET_CFG | 0 | [2:0] count, [3] opt, [4] pindirs |
| 0x0E | SHIFT_CFG | 0x03 | [0] OUT right, [1] IN right, [2] autopull, [3] autopush, [5:4] FIFO_BYTES-1, [6] TX MSB-align, [7] RX MSB-align |
| 0x0F | PULL_THRESH | 0 | 0 = 32 |
| 0x10 | PUSH_THRESH | 0 | 0 = 32 |
| 0x11 | FIFO_LEVEL | R | [2:0] TX level, [6:4] RX level |
| 0x12 | PC | R | current PC |
| 0x13 | CHAIN_CFG | 0 | [0] send pushes to SM(n+1)'s TX FIFO instead of own RX FIFO |

*TX MSB-align* places a 1-3 byte host word in the top bytes of the 32-bit
FIFO word (for MSB-first programs that shift left); *RX MSB-align* reads the
top bytes of the RX word (for programs that shift right and push fewer than
32 bits).

## Pin control

All SMs and the host write into one set of 16 output latches and 8 direction
latches. Within a clock the writes are applied host first, then SM0..SM3, then
the line-code engine; the last one wins a conflict. Pins only change when written:
outputs hold their value while an SM is stalled or disabled.
Output enables are only needed on uio pins; uo pins are always outputs.
