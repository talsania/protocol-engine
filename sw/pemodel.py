# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""pemodel - reference model of one protocol engine (docs/isa.md v0.2, sections 5-10).

Granularity is one engine *tick* (Engine.tick()). The clock divider is modelled
separately by Engine.clock() (one system clock), but tests normally call tick()
directly. Synchroniser latency and the host SPI port are not modelled.

    shared = Shared(gpio_in=0)          # program memory, flags, GPIO input levels
    eng = Engine(shared)
    eng.load(peasm.assemble(src))       # program words + config registers
    eng.start()                         # restart + enable
    eng.push_tx(0x55)
    for _ in range(100):
        eng.tick()
        print(eng.pin_out & 1)

GPIO input: Shared.gpio_in is either an int or a zero-argument callable
returning the 16 input levels; it is read every time the engine samples a pin.
GPIO 12..15 always read as 0 (spec section 1).

Resolutions of spec ambiguities are marked "AMBIGUITY:" below and listed in sw/README.md.
"""

from collections import deque

M32 = 0xFFFFFFFF
FIFO_DEPTH = 2      # TX / RX FIFO depth in words (all engines)
CRC_ENGINES = (0,)  # only engine 0 has a CRC unit
GPIO_MASK = 0x0FFF   # GPIO 12..15 are unconnected and read as 0


def _mask(n):
    return (1 << n) - 1


def bitrev32(v):
    return int(f"{v & M32:032b}"[::-1], 2)


class Shared:
    """State shared by all engines: program memory, flags, GPIO input levels."""

    def __init__(self, gpio_in=0):
        self.mem = [0] * 32
        self.flags = 0
        self.gpio_in = gpio_in

    def gpio(self):
        v = self.gpio_in() if callable(self.gpio_in) else self.gpio_in
        return v & GPIO_MASK

    def gpio_bit(self, p):
        return (self.gpio() >> (p & 15)) & 1

    def flag(self, i):
        return (self.flags >> (i & 7)) & 1

    def set_flag(self, i):
        self.flags |= 1 << (i & 7)

    def clear_flag(self, i):
        self.flags &= ~(1 << (i & 7)) & 0xFF

    def write_flags(self, bits):
        """Host CONTROL 0xF1: flags = bits."""
        self.flags = bits & 0xFF

    def load_words(self, words, base=0):
        for i, w in enumerate(words):
            self.mem[(base + i) & 31] = w & 0xFFFF


class Engine:
    """One engine. Config registers are in self.regs[0..15] (X/Y writes go to x/y)."""

    def __init__(self, shared=None, index=0):
        self.shared = shared if shared is not None else Shared()
        self.index = index
        self.has_crc = index in CRC_ENGINES
        self.reset()

    # ------------------------------------------------------------ control --
    def reset(self):
        """rst_n low: everything cleared; config = 0 except WRAP_TOP = 31, CLKDIV = 0x100.
        AMBIGUITY: 'clears everything' is taken literally (OSR count = 0 too);
        call restart() (or start()) before running."""
        self.regs = [0] * 16
        self.regs[0] = 0x000100
        self.regs[2] = 31 << 8
        self.x = self.y = 0
        self.pc = 0
        self.delay = 0
        self.isr = self.osr = 0
        self.isr_count = self.osr_count = 0
        self.acc = 0
        self.stuff_run = 0
        self.nrzi_last = 0
        self.timeout = 0
        self.tx = deque()
        self.rx = deque()
        self.crc = 0
        self.pin_out = self.pin_dir = 0
        self.cond_sel = 0
        self.enabled = False
        self.stalled = False
        self.wait_active = False
        self.wait_timer = 0
        self.ticks = 0

    def restart(self):
        """CONTROL restart bit (spec section 3). X, Y and NRZI 'last' untouched."""
        self.pc = self.start_addr
        self.delay = 0
        self.isr = self.osr = 0
        self.isr_count = 0
        self.osr_count = 32
        self.acc = 0
        self.stuff_run = 0
        self.timeout = 0
        self.tx.clear()
        self.rx.clear()
        self.crc = self.regs[6]
        self.pin_out = self.pin_dir = 0
        self.cond_sel = (self.regs[2] >> 25) & 7
        self.stalled = False
        self.wait_active = False   # internal WAIT timeout state
        self.wait_timer = 0

    def start(self):
        self.restart()
        self.enabled = True

    def write_cfg(self, r, value):
        value &= M32
        if r == 10:
            self.x = value
        elif r == 11:
            self.y = value
        elif (r & 15) in (5, 6, 7, 8) and not self.has_crc:
            pass                    # no CRC unit: CRC config writes are ignored
        else:
            self.regs[r & 15] = value

    def load(self, prog, base=None, restart=True):
        """Load a peasm.Program (or anything with .words/.origin/.config) into
        shared memory and this engine's config registers."""
        if base is not None and hasattr(prog, "relocate"):
            prog = prog.relocate(base)
        self.shared.load_words(prog.words, prog.origin)
        for r, v in sorted(prog.config.items()):
            self.write_cfg(int(r), v)
        if restart:
            self.restart()

    # host-side FIFO access
    def push_tx(self, value):
        """Host push; returns False (dropped) if the TX FIFO is full."""
        if len(self.tx) >= FIFO_DEPTH:
            return False
        self.tx.append(value & M32)
        return True

    def pop_rx(self):
        """Host pop; 0 if the RX FIFO is empty."""
        return self.rx.popleft() if self.rx else 0

    # ------------------------------------------------------- config fields --
    clkdiv = property(lambda s: s.regs[0] & 0xFFFFFF)
    out_base = property(lambda s: s.regs[1] & 15)
    set_base = property(lambda s: (s.regs[1] >> 4) & 15)
    set_count = property(lambda s: (s.regs[1] >> 8) & 7)
    side_base = property(lambda s: (s.regs[1] >> 12) & 15)
    side_count = property(lambda s: (s.regs[1] >> 16) & 3)
    in_base = property(lambda s: (s.regs[1] >> 20) & 15)
    jmp_pin = property(lambda s: (s.regs[1] >> 24) & 15)
    wrap_bottom = property(lambda s: s.regs[2] & 31)
    wrap_top = property(lambda s: (s.regs[2] >> 8) & 31)
    start_addr = property(lambda s: (s.regs[2] >> 16) & 31)
    open_drain = property(lambda s: (s.regs[2] >> 24) & 1)
    in_right = property(lambda s: s.regs[3] & 1)
    out_right = property(lambda s: (s.regs[3] >> 1) & 1)
    autopush = property(lambda s: (s.regs[3] >> 2) & 1)
    autopull = property(lambda s: (s.regs[3] >> 3) & 1)
    # AMBIGUITY: "0 means 32" is applied to PUSH_THRESH as well as PULL_THRESH.
    push_thresh = property(lambda s: ((s.regs[3] >> 8) & 31) or 32)
    pull_thresh = property(lambda s: ((s.regs[3] >> 16) & 31) or 32)
    nrzi = property(lambda s: s.regs[4] & 1)
    stuff_en = property(lambda s: (s.regs[4] >> 1) & 1)
    stuff_len = property(lambda s: (s.regs[4] >> 4) & 7)
    crc_poly = property(lambda s: s.regs[5])
    crc_init = property(lambda s: s.regs[6])
    crc_check = property(lambda s: s.regs[7])
    crc_width = property(lambda s: (s.regs[8] & 31) + 1)
    crc_src = property(lambda s: (s.regs[8] >> 8) & 1)
    crc_enable = property(lambda s: (s.regs[8] >> 9) & 1)
    timer = property(lambda s: s.regs[9] & 0xFFFF)

    # ---------------------------------------------------------- helpers ----
    def _set_pin(self, attr, p, v):
        bit = 1 << (p & 15)
        cur = getattr(self, attr)
        setattr(self, attr, (cur | bit) if v & 1 else (cur & ~bit & 0xFFFF))

    def _gpio(self, p):
        return self.shared.gpio_bit(p)

    def _pins_value(self, n):
        """n bits from GPIO IN_BASE + i (wrapping), GPIO IN_BASE is bit 0."""
        g = self.shared.gpio()
        v = 0
        for i in range(n):
            v |= ((g >> ((self.in_base + i) & 15)) & 1) << i
        return v

    def tx_level(self):
        return len(self.tx)

    def rx_level(self):
        return len(self.rx)

    def engine_status(self):
        """MOV source STATUS (engine view)."""
        return ((len(self.tx) == 0)
                | (len(self.rx) >= FIFO_DEPTH) << 1
                | (len(self.tx) & 7) << 2
                | (len(self.rx) & 7) << 5
                | (self.shared.flags & 0xFF) << 8
                | (self.timeout & 1) << 16
                | (self.stuff_run & 31) << 17)

    def cond(self):
        """COND (spec section 7) for the current COND_SEL."""
        c = self.cond_sel
        if c == 0:
            return self._gpio(self.jmp_pin)
        if c == 1:
            return int(bool(self.stuff_en) and self.stuff_run == self.stuff_len)
        if c == 2:
            if not self.has_crc:
                return 0
            m = _mask(self.crc_width)
            return int((self.crc & m) == (self.crc_check & m))
        if c == 3:
            return self.timeout
        if c == 4:
            return int(len(self.tx) > 0)
        if c == 5:
            return int(len(self.rx) < FIFO_DEPTH)
        if c == 6:
            return (self.osr & 1) if self.out_right else (self.osr >> 31) & 1
        return self.x & 1

    def _crc_bit(self, b):
        w = self.crc_width
        m = _mask(w)
        fb = ((self.crc >> (w - 1)) & 1) ^ (b & 1)
        self.crc = (self.crc << 1) & m
        if fb:
            self.crc ^= self.crc_poly & m

    def _crc_feed(self, src, bits):
        """bits: iterable in wire order. Only when ENABLE and SRC matches."""
        if self.crc_enable and self.crc_src == src:
            for b in bits:
                self._crc_bit(b)

    def _shift_in(self, data, n):
        """ISR shift with autopush. Returns False (stall, no effect) if an
        autopush would be needed and the RX FIFO is full."""
        data &= _mask(n)
        new_count = min(32, self.isr_count + n)
        do_push = self.autopush and new_count >= self.push_thresh
        if do_push and len(self.rx) >= FIFO_DEPTH:
            return False
        if self.in_right:
            self.isr = ((self.isr >> n) | (data << (32 - n))) & M32
        else:
            self.isr = ((self.isr << n) | data) & M32
        self.isr_count = new_count
        if do_push:
            self.rx.append(self.isr)
            self.isr = 0
            self.isr_count = 0
        return True

    def _autopull(self):
        """Returns False (stall) if autopull is needed and TX is empty."""
        if self.autopull and self.osr_count >= self.pull_thresh:
            if not self.tx:
                return False
            self.osr = self.tx.popleft()
            self.osr_count = 0
        return True

    def _shift_out(self, n):
        """Take n bits from the OSR. Returns (data, bits in wire order)."""
        if self.out_right:
            data = self.osr & _mask(n)
            self.osr = (self.osr >> n) & M32
            order = [(data >> i) & 1 for i in range(n)]
        else:
            data = (self.osr >> (32 - n)) & _mask(n)
            self.osr = (self.osr << n) & M32
            order = [(data >> i) & 1 for i in reversed(range(n))]
        self.osr_count = min(32, self.osr_count + n)
        return data, order

    # -------------------------------------------------------------- tick ---
    def clock(self):
        """One system clock through the fractional divider (spec section 5).
        Returns True if the engine ticked."""
        if not self.enabled:
            return False
        div = max(0x100, self.clkdiv)
        if self.acc + 256 >= div:
            self.acc = (self.acc + 256 - div) & 0xFFFFFF
            self.tick()
            return True
        self.acc = (self.acc + 256) & 0xFFFFFF
        return False

    def tick(self):
        """One engine tick: count down a pending delay, or attempt the
        instruction at PC. Returns True if an instruction executed."""
        if not self.enabled:
            return False
        self.ticks += 1
        if self.delay:
            self.delay -= 1
            self.stalled = False
            return False
        word = self.shared.mem[self.pc & 31]
        op, ds, x = word >> 13, (word >> 8) & 31, word & 0xFF
        s = self.side_count
        dbits = 5 - s
        delay = ds & _mask(dbits)
        side = ds >> dbits
        executed, jump = self._execute(op, x)
        # Side-set on every attempted tick, including stalls.
        # AMBIGUITY: applied after the instruction's own pin effect, so side-set
        # wins when both write the same pin_out bit in one tick.
        for i in range(s):
            self._set_pin("pin_out", self.side_base + i, (side >> i) & 1)
        self.stalled = not executed
        if executed:
            if jump is not None:
                self.pc = jump & 31
            elif self.pc == self.wrap_top:
                self.pc = self.wrap_bottom
            else:
                self.pc = (self.pc + 1) & 31
            self.delay = delay
        return executed

    def run(self, n, probe=None):
        """Tick n times; returns [probe(self) after each tick] (default pin_out)."""
        probe = probe or (lambda e: e.pin_out)
        out = []
        for _ in range(n):
            self.tick()
            out.append(probe(self))
        return out

    # ------------------------------------------------------ instructions ---
    def _execute(self, op, x):
        return (self._jmp, self._wait, self._in, self._out, self._pushpull,
                self._mov, self._flag, self._set)[op](x)

    def _jmp(self, x):
        cond, addr = x >> 5, x & 31
        if cond == 0:
            taken = True
        elif cond == 1:
            taken = self.x == 0
        elif cond == 2:
            taken = self.x != 0
            self.x = (self.x - 1) & M32
        elif cond == 3:
            taken = self.y == 0
        elif cond == 4:
            taken = self.y != 0
            self.y = (self.y - 1) & M32
        elif cond == 5:
            taken = self.x != self.y
        elif cond == 6:
            taken = bool(self.cond())
        else:
            taken = self.osr_count < self.pull_thresh
        return True, (addr if taken else None)

    def _wait(self, x):
        pol, src, idx = x >> 7, (x >> 5) & 3, x & 31
        if src == 0:
            v = self._gpio(idx & 15)
        elif src == 1:
            v = self._gpio(self.in_base + (idx & 15))
        elif src == 2:
            v = self.shared.flag(idx & 7)
        else:
            v = self.cond()
        if v == pol:
            self.wait_active = False
            return True, None
        if self.timer == 0:
            return False, None
        # AMBIGUITY (timeout): the first stalled tick loads TIMER, each later
        # stalled attempt decrements it; the attempt on which it reaches 0
        # executes. So with TIMER = T the WAIT stalls T ticks, executes on the next.
        if not self.wait_active:
            self.wait_active = True
            self.wait_timer = self.timer
            return False, None
        self.wait_timer -= 1
        if self.wait_timer == 0:
            self.wait_active = False
            self.timeout = 1
            return True, None
        return False, None

    def _in(self, x):
        src, n = x >> 5, (x & 31) or 32
        if src == 4:
            return self._dec()
        if src == 0:
            data = self._pins_value(n)
        elif src == 1:
            data = self.x
        elif src == 2:
            data = self.y
        elif src == 3:
            data = 0
        elif src == 5:
            data = self.isr
        elif src == 6:
            data = self.osr
        else:
            data = self.crc
        data &= _mask(n)
        if not self._shift_in(data, n):
            return False, None
        if n <= 8:
            # AMBIGUITY: data bit 0 first for every IN source (spec names PINS only).
            self._crc_feed(0, [(data >> i) & 1 for i in range(n)])
        return True, None

    def _dec(self):
        g = self._gpio(self.in_base)
        if self.nrzi:
            v = 1 if g == self.nrzi_last else 0
        else:
            v = g
        if self.stuff_en and self.stuff_run == self.stuff_len:
            self.stuff_run = 0          # stuff bit: dropped, no shift, no autopush
        else:
            if not self._shift_in(v, 1):
                return False, None      # stall: nothing changes (incl. NRZI last)
            if self.stuff_en:
                self.stuff_run = min(7, self.stuff_run + 1) if v else 0
            self._crc_feed(0, [v])
        if self.nrzi:
            self.nrzi_last = g
        return True, None

    def _out(self, x):
        dst, n = x >> 5, (x & 31) or 32
        if dst == 7:
            return self._enc()
        if not self._autopull():
            return False, None
        data, order = self._shift_out(n)
        if n <= 8:
            self._crc_feed(1, order)
        jump = None
        if dst == 0:
            # AMBIGUITY: for n > 16 the pin range wraps and later bits overwrite.
            for i in range(n):
                self._set_pin("pin_out", self.out_base + i, data >> i)
        elif dst == 1:
            self.x = data
        elif dst == 2:
            self.y = data
        elif dst == 4:
            for i in range(n):
                self._set_pin("pin_dir", self.out_base + i, data >> i)
        elif dst == 5:
            jump = data & 31
        elif dst == 6:
            self.isr = data
            self.isr_count = n
        return True, jump

    def _enc(self):
        if self.stuff_en and self.stuff_run == self.stuff_len:
            v = 0
            self.stuff_run = 0          # stuffed 0: OSR not shifted, no autopull
        else:
            if not self._autopull():
                return False, None
            v, order = self._shift_out(1)
            if self.stuff_en:
                # AMBIGUITY: the 0..7 counter saturates at 7 (only reachable if
                # STUFF_LEN changes mid-stream).
                self.stuff_run = min(7, self.stuff_run + 1) if v else 0
            self._crc_feed(1, order)
        p = self.out_base
        if self.nrzi:
            if v == 0:
                self.pin_out ^= 1 << (p & 15)
        else:
            self._set_pin("pin_out", p, v)
        return True, None

    def _pushpull(self, x):
        pull, ifc, block, crcclr = x >> 7, (x >> 6) & 1, (x >> 5) & 1, (x >> 4) & 1
        if not pull:
            if ifc and self.isr_count < self.push_thresh:
                pass
            elif len(self.rx) >= FIFO_DEPTH:
                if block:
                    return False, None
                self.isr = 0
                self.isr_count = 0
            else:
                self.rx.append(self.isr)
                self.isr = 0
                self.isr_count = 0
        else:
            if ifc and self.osr_count < self.pull_thresh:
                pass
            elif not self.tx:
                if block:
                    return False, None
                self.osr = self.x
                self.osr_count = 0
            else:
                self.osr = self.tx.popleft()
                self.osr_count = 0
        # AMBIGUITY: crcclr acts whenever the instruction executes, including the
        # do-nothing (iffull/ifempty) and noblock-drop cases.
        if crcclr:
            self.crc = self.crc_init
        return True, None

    def _mov(self, x):
        dst, op, src = x >> 5, (x >> 3) & 3, x & 7
        v = [lambda: self._pins_value(16), lambda: self.x, lambda: self.y, lambda: 0,
             lambda: self.isr, lambda: self.osr, lambda: self.crc,
             self.engine_status][src]() & M32
        if op == 1:
            v = ~v & M32
        elif op == 2:
            v = bitrev32(v)
        jump = None
        if dst == 0:
            for i in range(16):
                self._set_pin("pin_out", self.out_base + i, v >> i)
        elif dst == 1:
            self.x = v
        elif dst == 2:
            self.y = v
        elif dst == 3:
            self.isr, self.isr_count = v, 0
        elif dst == 4:
            self.osr, self.osr_count = v, 0
        elif dst == 5:
            jump = v & 31
        elif dst == 6:
            # AMBIGUITY: CRC = v stored as given (32 bits); updates/compares mask it.
            self.crc = v if self.has_crc else 0
        else:
            for i in range(16):
                self._set_pin("pin_dir", self.out_base + i, v >> i)
        return True, jump

    def _flag(self, x):
        if x & 0x80:
            if x & 1:
                self.acc = 0
            if x & 2:
                self.stuff_run = 0
                self.nrzi_last = self._gpio(self.in_base)
            if x & 4:
                self.timeout = 0
            if x & 8:
                self.crc = self.crc_init
            return True, None
        action, idx = (x >> 5) & 3, x & 7
        if action == 0:
            self.shared.set_flag(idx)
        elif action == 1:
            self.shared.clear_flag(idx)
        elif action == 2:
            if not self.shared.flag(idx):
                return False, None
            self.shared.clear_flag(idx)
        return True, None

    def _set(self, x):
        dst, data = x >> 5, x & 31
        if dst == 0:
            for i in range(self.set_count):
                self._set_pin("pin_out", self.set_base + i, data >> i)
        elif dst == 1:
            self.x = data
        elif dst == 2:
            self.y = data
        elif dst == 4:
            for i in range(self.set_count):
                self._set_pin("pin_dir", self.set_base + i, data >> i)
        elif dst == 5:
            self.cond_sel = data & 7
        return True, None


def pin_fabric(engines):
    """Combine engines' pin registers (spec 'Pin fabric'). Returns (oe, value),
    16 bits each; GPIO 12..15 outputs are kept for inspection."""
    oe = val = 0
    for p in range(16):
        drv = None
        for e in sorted(engines, key=lambda e: e.index):
            if (e.pin_dir >> p) & 1:
                drv = e          # highest-numbered engine with pin_dir = 1 wins
        if drv is None:
            continue
        o = (drv.pin_out >> p) & 1
        if drv.open_drain:
            if o == 0:
                oe |= 1 << p
        else:
            oe |= 1 << p
            val |= o << p
    return oe, val
