from machine import Pin, SoftSPI

from pea_programs import CRCS, LINE_TABLE, PROGRAMS

R_ID, R_CTRL, R_RESTART, R_IRQ = 0x00, 0x02, 0x03, 0x04
R_FIFO_STAT, R_IMEM_ADDR, R_IMEM_DATA = 0x06, 0x08, 0x09
R_PIN_SET_LO, R_PIN_CLR_LO, R_PIN_SET_HI, R_PIN_CLR_HI = 0x0A, 0x0B, 0x0C, 0x0D
R_OE_SET, R_OE_CLR, R_FIFO0 = 0x0E, 0x0F, 0x10
FIFO_LEVEL, CHAIN_CFG = 0x11, 0x13
R_IMEM_BANK, R_LT_ADDR, R_LT_DATA, R_LDIV_L, R_LINE_CRC = 0x14, 0x15, 0x16, 0x17, 0x1E
IMEM_WORDS = 256            # per pair of state machines (SM0/SM1, SM2/SM3)
ADDR_BITS = 0xC003F         # jump address bits of an instruction


def UIO(n): return n
def UO(n): return 8 + n
def UI(n): return 16 + n
def sm_base(sm): return 0x20 * (sm + 1)


class PEA:
    def __init__(self, sck, mosi, miso, cs, baud=2_000_000, sys_hz=50_000_000):
        self.cs = cs
        self.cs.init(Pin.OUT, value=1)
        # SCK must stay <= sys_hz / 8
        self.spi = SoftSPI(baudrate=baud, polarity=0, phase=0, sck=sck, mosi=mosi, miso=miso)
        self.sys_hz = sys_hz
        self.next_free = [0, 0]

    # raw access
    def _xfer(self, frame):
        buf = bytearray(frame)
        self.cs.value(0)
        self.spi.write_readinto(buf, buf)
        self.cs.value(1)
        return buf

    def write(self, addr, data):
        self._xfer(bytes([0x02, addr]) + bytes(data))

    def read(self, addr, n=1):
        return list(self._xfer(bytes([0x03, addr]) + bytes(n)))[2:]

    def ident(self):
        return self.read(R_ID, 2)

    # programs
    def load(self, name, sm=0, origin=None):
        """Load a program for state machine sm; returns its origin."""
        p = PROGRAMS[name]
        n = len(p['code'])
        if origin is None:
            origin = self.next_free[sm >> 1]
            self.next_free[sm >> 1] += n
        if origin + n > IMEM_WORDS:
            raise ValueError('instruction memory full')
        data = bytearray()
        for i, w in enumerate(p['code']):
            if i in p['jmp_fixups']:
                a = ((w & 0x3F) | (w >> 18 & 3) << 6) + origin
                w = (w & ~ADDR_BITS) | (a & 0x3F) | (a >> 6 & 3) << 18
            data += w.to_bytes(4, 'little')
        self.write(R_IMEM_BANK, [sm >> 1])
        self.write(R_IMEM_ADDR, [origin])
        self.write(R_IMEM_DATA, data)
        return origin

    def load_data(self, data, origin, sm=0):
        """Bytes for programs that use mem[y], 4 to a word."""
        self.write(R_IMEM_BANK, [sm >> 1])
        self.write(R_IMEM_ADDR, [origin])
        self.write(R_IMEM_DATA, bytes(data) + bytes(-len(data) % 4))

    def read_memory(self, origin, nbytes, sm=0):
        self.write(R_IMEM_BANK, [sm >> 1])
        self.write(R_IMEM_ADDR, [origin])
        return bytes(self.read(R_IMEM_DATA, nbytes))

    def line(self, sym_hz, tx_pin=15, tx_diff=False, tx_od=False, rx_pin=15, rx_pair=False,
             rx_resync=True, tx_sm=0, rx_sm=0, arbitrate=False, crc=None):
        """Load the line-code table and configure the engine.
        crc: 'usb', 'can', 'hdlc' or 'ethernet'."""
        data = bytearray()
        for w in LINE_TABLE:
            data += w.to_bytes(2, 'little')
        self.write(R_LT_ADDR, [0])
        self.write(R_LT_DATA, data)
        d = int(self.sys_hz * 256 / sym_hz + 0.5)
        self.write(R_LDIV_L, [d >> 8 & 0xFF, d >> 16, d & 0xFF,
                              tx_pin | tx_diff << 5 | tx_od << 6, rx_pin | rx_pair << 5 | rx_resync << 6,
                              tx_sm | rx_sm << 2 | arbitrate << 4])
        if crc:
            self.write(R_LINE_CRC, CRCS[crc])

    def config(self, sm, name, origin, tick_hz=None, clkdiv=(1, 0), out_base=0, out_count=0,
               set_base=0, set_count=0, in_base=0, sideset_base=0, jmp_pin=0,
               out_right=True, in_right=True, autopull=False, autopush=False,
               pull_thresh=32, push_thresh=32, fifo_bytes=1, tx_msb_align=False,
               rx_msb_align=False, chain=False, entry=None):
        p = PROGRAMS[name]
        if tick_hz:
            div = self.sys_hz / tick_hz
            if div < 2:
                raise ValueError('tick_hz must be <= sys_hz / 2')
            clkdiv = (int(div), int((div - int(div)) * 256 + 0.5) & 0xFF)
        start = origin + (p['labels'][entry] if entry else 0)
        shift = (out_right | in_right << 1 | autopull << 2 | autopush << 3
                 | ((fifo_bytes - 1) & 3) << 4 | tx_msb_align << 6 | rx_msb_align << 7)
        regs = [clkdiv[0] & 0xFF, clkdiv[0] >> 8, clkdiv[1],
                (origin + p['wrap_top']) & 0xFF, (origin + p['wrap_target']) & 0xFF, start & 0xFF,
                jmp_pin, out_base, out_count, set_base, set_count, in_base, sideset_base,
                p['sideset_cfg'], shift, pull_thresh & 0x1F, push_thresh & 0x1F]
        self.write(sm_base(sm), regs)
        self.write(sm_base(sm) + CHAIN_CFG, [int(chain)])

    def start(self, mask):
        self.write(R_RESTART, [mask | mask << 4])
        cur = self.read(R_CTRL)[0]
        self.write(R_CTRL, [(cur | mask) & 0x1F])

    def stop(self, mask):
        cur = self.read(R_CTRL)[0]
        self.write(R_CTRL, [cur & ~mask & 0x1F])

    # data
    def tx_full(self, sm):
        return bool(self.read(R_FIFO_STAT)[0] & (1 << sm))

    def rx_count(self, sm):
        return self.read(sm_base(sm) + FIFO_LEVEL)[0] >> 4

    def send(self, sm, data):
        """Blocking send; respects the 4-deep TX FIFO."""
        for b in data:
            while self.tx_full(sm):
                pass
            self.write(R_FIFO0 + sm, [b])

    def recv(self, sm, n=None, nbytes=1):
        n = self.rx_count(sm) if n is None else n
        return self.read(R_FIFO0 + sm, n * nbytes) if n else []

    # host-controlled pins (chip selects, resets, LEDs)
    def pin_high(self, pin):
        self.write(R_PIN_SET_LO if pin < 8 else R_PIN_SET_HI, [1 << (pin & 7)])

    def pin_low(self, pin):
        self.write(R_PIN_CLR_LO if pin < 8 else R_PIN_CLR_HI, [1 << (pin & 7)])

    def output_enable(self, mask8, on=True):
        self.write(R_OE_SET if on else R_OE_CLR, [mask8])
        
