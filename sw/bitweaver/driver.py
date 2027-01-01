"""
BitWeaver host driver.

Pure Python with no dependencies, so the same file runs on:
  - CPython (cocotb tests, through an async adapter in test/),
  - MicroPython on the RP2350 of the Tiny Tapeout demo board.

You supply one function, xfer(bytes) -> bytes, that performs a full SPI
transaction (CS low, clock out the bytes in mode 0, return what was read,
CS high). Keep SCK <= f_clk / 10.
"""

# register map ---------------------------------------------------------
CTRL, FSTAT, IRQ, IRQ_FORCE, HOSTIRQ_EN, ID, TIMER, DBG = range(8)
PADCTL = 0x10       # [13:0] output invert, [23:16] uio OE invert
TXF = 0x08          # + lane
RXF = 0x0C          # + lane
LANE_BASE = 0x20    # + 8 * lane + k
CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL, INSTR, BASE, ADDR, CRCPOLY = range(8)
IMEM = 0x40
CHIP_ID = 0x50454D31


def lane_reg(lane, k):
    return LANE_BASE + 8 * lane + k


# encoding helpers (shared with the async cocotb adapter) ------------------
def encode_write(addr, words):
    out = bytearray([0x80 | (addr & 0x7F)])
    for w in words:
        out += bytes([(w >> 24) & 255, (w >> 16) & 255, (w >> 8) & 255, w & 255])
    return bytes(out)


def encode_read(addr, n):
    return bytes([addr & 0x7F]) + bytes(4 * n)


def decode_read(rx, n):
    words = []
    for i in range(n):
        b = rx[1 + 4 * i: 5 + 4 * i]
        words.append((b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3])
    return words


def clkdiv_value(div):
    """CLKDIV register for a (fractional) divider 1.0 .. 65536."""
    if div < 1:
        raise ValueError("divider must be >= 1")
    i = int(div)
    frac = int(round((div - i) * 256))
    if frac == 256:
        i, frac = i + 1, 0
    if i == 1:
        frac = 0  # int=1 always ticks every cycle
    return ((i & 0xFFFF) << 16) | (frac << 8)


def shiftctrl_value(autopush=False, autopull=False, in_right=True, out_right=True,
                    push_thresh=32, pull_thresh=32, crc_mode=0):
    """crc_mode: 0 off, 1 feed OUT bits, 2 feed IN bits."""
    return (int(autopush) | (int(autopull) << 1) | (int(in_right) << 2) |
            (int(out_right) << 3) | ((push_thresh & 31) << 4) |
            ((pull_thresh & 31) << 9) | ((crc_mode & 3) << 14))


def pinctrl_value(out_base=0, out_count=0, set_base=0, set_count=0,
                  side_base=0, in_base=0):
    return ((out_base & 15) | ((out_count & 31) << 4) | ((set_base & 15) << 9) |
            ((set_count & 7) << 13) | ((side_base & 15) << 16) | ((in_base & 15) << 20))


NLANES = 3          # lanes built in silicon


def imem_addr(lane, offset, nlanes=NLANES):
    """Physical IMEM word address of offset (0..31) in a lane's window.

    IMEM is NLANES banks x 16 words; lane n's 32-word window is bank n
    followed by bank (n+1) mod NLANES."""
    offset &= 31
    return 16 * ((lane + (offset >> 4)) % nlanes) + (offset & 15)


def imem_writes(lane, base, words):
    """(addr, [words]) bursts that load words at offset base of a lane's window
    (split where the physical address wraps from 63 to 0)."""
    out, cur, start = [], [], None
    for i, w in enumerate(words):
        a = imem_addr(lane, base + i)
        if cur and a != start + len(cur):
            out.append((IMEM + start, cur))
            cur = []
        if not cur:
            start = a
        cur.append(w)
    if cur:
        out.append((IMEM + start, cur))
    return out


def lane_setup_writes(lane, prog, base=0, clkdiv=1.0, shift=None, pins=None,
                      jmp_pin=0, status_sel=0, status_n=0, crc_poly=None):
    """List of (addr, [words]) writes that load and configure one lane.
    base = offset (0..31) of the program in the lane's 32-word window."""
    if base + len(prog.words) > 32:
        raise ValueError("program does not fit in the lane window at this base")
    w = imem_writes(lane, base, list(prog.words)) + [
        (lane_reg(lane, CLKDIV), [clkdiv_value(clkdiv)]),
        (lane_reg(lane, EXECCTRL), [prog.exec_ctrl(jmp_pin, status_sel, status_n)]),
        (lane_reg(lane, SHIFTCTRL), [shift if shift is not None else shiftctrl_value()]),
        (lane_reg(lane, PINCTRL), [pins if pins is not None else 0]),
        (lane_reg(lane, BASE), [base])]
    if crc_poly is not None:
        w.append((lane_reg(lane, CRCPOLY), [crc_poly]))
    return w


class BitWeaver:
    def __init__(self, xfer):
        self.xfer = xfer
        self.lane_en = 0

    def write(self, addr, words):
        if isinstance(words, int):
            words = [words]
        self.xfer(encode_write(addr, words))

    def read(self, addr, n=1):
        return decode_read(self.xfer(encode_read(addr, n)), n)

    def read1(self, addr):
        return self.read(addr, 1)[0]

    def check_id(self):
        return self.read1(ID) == CHIP_ID

    def setup_lane(self, lane, prog, **kw):
        for addr, words in lane_setup_writes(lane, prog, **kw):
            self.write(addr, words)

    def exec(self, lane, instr):
        """Force-execute one 16-bit instruction on a lane."""
        self.write(lane_reg(lane, INSTR), instr)

    def enable(self, mask, restart=True):
        self.lane_en |= mask
        r = (mask << 4) | (mask << 8) if restart else 0
        self.write(CTRL, self.lane_en | r)

    def disable(self, mask):
        self.lane_en &= ~mask
        self.write(CTRL, self.lane_en)

    def put(self, lane, words):
        if isinstance(words, int):
            words = [words]
        for w in words:
            while self.read1(FSTAT) & (1 << (12 + lane)):
                pass
            self.write(TXF + lane, w)

    def get(self, lane, timeout=10000):
        for _ in range(timeout):
            if not self.read1(FSTAT) & (1 << lane):
                return self.read1(RXF + lane)
        raise TimeoutError("RX FIFO empty")


# I2C helpers (for programs/i2c.bw + programs/i2c_seq.bw) -------------------
# i2c_seq table: index = (SCL << 1) | SDA
I2C_SEQ = [0xF780, 0xF781, 0xFF80, 0xFF81]
SC0_SD0, SC0_SD1, SC1_SD0, SC1_SD1 = I2C_SEQ


def _i2c_exec(seq):
    return [((len(seq) - 1) << 10) << 16] + [i << 16 for i in seq]


def i2c_start():
    return _i2c_exec([SC1_SD0, SC0_SD0])


def i2c_stop():
    return _i2c_exec([SC0_SD0, SC1_SD0, SC1_SD1])


def i2c_repstart():
    return _i2c_exec([SC0_SD1, SC1_SD1, SC1_SD0, SC0_SD0])


def i2c_write_byte(b):
    return [((b & 0xFF) << 1 | 1) << 16]


def i2c_read_byte(last=False):
    return [((0xFF << 1) | ((1 << 9) | 1 if last else 0)) << 16]


def i2c_transaction(addr, write=b"", read=0):
    """TX FIFO words for: START addr+W data... [RSTART addr+R read n] STOP."""
    w = []
    if write or not read:
        w += i2c_start() + i2c_write_byte(addr << 1)
        for b in write:
            w += i2c_write_byte(b)
    if read:
        w += (i2c_repstart() if write else i2c_start()) + i2c_write_byte(addr << 1 | 1)
        for i in range(read):
            w += i2c_read_byte(last=(i == read - 1))
    return w + i2c_stop()


def i2c_rx_count(addr, write=b"", read=0):
    """How many RX FIFO bytes the lane produces for i2c_transaction()."""
    n = (1 + len(write)) if (write or not read) else 0
    return n + ((1 + read) if read else 0)


# open-drain pad setup for SDA (pin) and SCL (pin + 1)
def i2c_padctl(sda_pin):
    m = 3 << sda_pin
    return (m & 0xFF) << 16
