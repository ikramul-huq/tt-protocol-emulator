# SPDX-FileCopyrightText: © 2026 Ikramul Huq
# SPDX-License-Identifier: Apache-2.0
"""Cycle-based bus models attached to bwenv.Env (each has drive(env))."""


class UartMonitor:
    """Decodes 8N1 frames on a lane GPIO output. bit_cycles = clocks per bit."""

    def __init__(self, pin, bit_cycles):
        self.pin = pin
        self.bit = bit_cycles
        self.bytes = []
        self.framing_errors = 0
        self._prev = None
        self._t = None
        self._val = 0
        self._n = 0

    def drive(self, env):
        v = env.gpio_out(self.pin)
        if self._prev is None:
            self._prev = v
        if self._t is None:
            if self._prev == 1 and v == 0:
                self._t = 0
                self._n = -1
                self._val = 0
        else:
            self._t += 1
            # sample in the middle of each bit
            if self._t == self.bit // 2 + (self._n + 1) * self.bit:
                if self._n == -1:
                    if v != 0:
                        self._t = None  # glitch
                elif self._n < 8:
                    self._val |= v << self._n
                else:
                    if v != 1:
                        self.framing_errors += 1
                    self.bytes.append(self._val)
                    self._t = None
                self._n += 1
        self._prev = v


class UartDriver:
    """Sends 8N1 frames into chip input ui_in[bit]."""

    def __init__(self, gpio_bit, bit_cycles):
        self.b = gpio_bit
        self.bit = bit_cycles
        self.queue = []
        self._frame = None
        self._t = 0

    def send(self, data, stop_bit=1):
        for c in data:
            self.queue.append([0] + [(c >> i) & 1 for i in range(8)] + [stop_bit, 1])

    @property
    def busy(self):
        return bool(self.queue) or self._frame is not None

    def drive(self, env):
        if self._frame is None and self.queue:
            self._frame = self.queue.pop(0)
            self._t = 0
        level = 1
        if self._frame is not None:
            idx = self._t // self.bit
            if idx >= len(self._frame):
                self._frame = None
            else:
                level = self._frame[idx]
                self._t += 1
        env.gpio_in = (env.gpio_in & ~(1 << self.b)) | (level << self.b)


class Loopback:
    """Connect a lane output GPIO back to an input bit of ui_in."""

    def __init__(self, out_pin, in_bit):
        self.o, self.i = out_pin, in_bit

    def drive(self, env):
        v = env.gpio_out(self.o)
        env.gpio_in = (env.gpio_in & ~(1 << self.i)) | (v << self.i)


class SpiTarget:
    """Mode-0 SPI target. MISO goes to ui_in[miso_bit]."""

    def __init__(self, sck, mosi, cs, miso_bit, reply=b""):
        self.sck, self.mosi, self.cs, self.mb = sck, mosi, cs, miso_bit
        self.reply = list(reply)
        self.received = []
        self.frames = []   # bytes per CS-low frame
        self._cur = []
        self._psck = 0
        self._pcs = 1
        self._sh_in = 0
        self._nin = 0
        self._out = 0xFF
        self._nout = 0
        self.miso = 1
        self._armed = False

    def _next_out(self):
        self._out = self.reply.pop(0) if self.reply else 0xFF
        self._nout = 0
        self.miso = (self._out >> 7) & 1

    def drive(self, env):
        sck = env.gpio_out(self.sck)
        cs = env.gpio_out(self.cs)
        if not self._armed:          # ignore the CS level at power-up
            self._armed = cs == 1
            self._pcs, self._psck = cs, sck
            return
        if self._pcs == 1 and cs == 0:
            self._sh_in = self._nin = 0
            self._cur = []
            self._next_out()
        if self._pcs == 0 and cs == 1 and self._cur:
            self.frames.append(bytes(self._cur))
        if cs == 0:
            if self._psck == 0 and sck == 1:
                self._sh_in = ((self._sh_in << 1) | env.gpio_out(self.mosi)) & 0xFF
                self._nin += 1
                if self._nin == 8:
                    self.received.append(self._sh_in)
                    self._cur.append(self._sh_in)
                    self._nin = 0
            elif self._psck == 1 and sck == 0:
                self._nout += 1
                if self._nout == 8:
                    self._next_out()
                else:
                    self.miso = (self._out >> (7 - self._nout)) & 1
        self._psck, self._pcs = sck, cs
        env.gpio_in = (env.gpio_in & ~(1 << self.mb)) | (self.miso << self.mb)


class I2cTarget:
    """I2C target with a 256-byte register file (EEPROM-like)."""

    def __init__(self, sda_pin, scl_pin, addr=0x50, stretch=0):
        self.sda_pin, self.scl_pin, self.addr = sda_pin, scl_pin, addr
        self.mem = bytearray(256)
        self.reg = 0
        self.stretch = stretch      # clocks to hold SCL low after each byte
        self.state = "idle"
        self.pull_sda = False
        self.pull_scl = False
        self._psda = self._pscl = 1
        self._sh = self._n = 0
        self._first = False
        self._rbyte = 0
        self._next = None
        self._stretch_cnt = 0
        self.log = []

    def _line(self, env, pin, pull):
        oe = (env.uio_oe >> pin) & 1
        out = (env.uio_out >> pin) & 1
        chip_low = oe and not out
        return 0 if (chip_low or pull) else 1

    def drive(self, env):
        sda = self._line(env, self.sda_pin, self.pull_sda)
        scl = self._line(env, self.scl_pin, self.pull_scl)
        if self._stretch_cnt:
            self._stretch_cnt -= 1
            self.pull_scl = self._stretch_cnt > 0
        if scl and self._pscl and self._psda and not sda:          # START
            self.state, self._sh, self._n = "addr", 0, 0
            self.pull_sda = False
            self.log.append("S")
        elif scl and self._pscl and not self._psda and sda:        # STOP
            self.state = "idle"
            self.pull_sda = False
            self.log.append("P")
        elif not self._pscl and scl:                               # SCL rise
            if self.state in ("addr", "write"):
                self._sh = ((self._sh << 1) | sda) & 0xFF
                self._n += 1
            elif self.state == "rack":
                self._master_ack = (sda == 0)
        elif self._pscl and not scl:                               # SCL fall
            if self.state in ("addr", "write") and self._n == 8:
                b = self._sh
                if self.state == "addr":
                    if (b >> 1) == self.addr:
                        self._next = "read" if b & 1 else "write"
                        self._first = True
                        self.pull_sda = True
                        self.state = "ack"
                        self.log.append(f"A{b:02x}")
                    else:
                        self.state = "idle"
                        self.log.append(f"N{b:02x}")
                else:
                    if self._first:
                        self.reg = b
                        self._first = False
                    else:
                        self.mem[self.reg] = b
                        self.reg = (self.reg + 1) & 0xFF
                    self.log.append(f"W{b:02x}")
                    self.pull_sda = True
                    self.state = "ack"
                    self._next = "write"
                if self.stretch:
                    self._stretch_cnt = self.stretch
                    self.pull_scl = True
            elif self.state == "ack":
                self.pull_sda = False
                self._sh = self._n = 0
                if self._next == "read":
                    self._load()
                else:
                    self.state = "write"
            elif self.state == "read":
                self._n += 1
                if self._n < 8:
                    self.pull_sda = not ((self._rbyte >> (7 - self._n)) & 1)
                else:
                    self.pull_sda = False
                    self.state = "rack"
            elif self.state == "rack":
                if self._master_ack:
                    self._load()
                else:
                    self.state = "idle"
        self._psda, self._pscl = sda, scl
        # publish our open-drain pulls as the external level on the pads
        ext = env.uio_ext
        for pin, pull in ((self.sda_pin, self.pull_sda), (self.scl_pin, self.pull_scl)):
            ext = (ext & ~(1 << pin)) | ((0 if pull else 1) << pin)
        env.uio_ext = ext

    def _load(self):
        self._rbyte = self.mem[self.reg]
        self.log.append(f"R{self._rbyte:02x}")
        self.reg = (self.reg + 1) & 0xFF
        self._n = 0
        self.pull_sda = not ((self._rbyte >> 7) & 1)
        self.state = "read"
