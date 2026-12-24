# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
#
# Self-contained smoke / directed tests for tt_um_talsania_protocol_engine.
# Instructions are hand-encoded from docs/isa.md with the tiny helpers below.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

CLK_NS = 16  # 16.667 ns is not divisible by 2 at ps resolution in cocotb 2.1

# ----------------------------------------------------------------------------
# Instruction encoding (docs/isa.md section 6)
# ----------------------------------------------------------------------------


def ins(op, ds, operand):
    return ((op & 7) << 13) | ((ds & 31) << 8) | (operand & 0xFF)


def JMP(cond, addr, ds=0):
    return ins(0, ds, (cond << 5) | addr)


def WAIT(pol, src, idx, ds=0):
    return ins(1, ds, (pol << 7) | (src << 5) | idx)


def IN(src, n, ds=0):
    return ins(2, ds, (src << 5) | (n & 31))


def OUT(dst, n, ds=0):
    return ins(3, ds, (dst << 5) | (n & 31))


def PUSH(ifc=0, blk=1, crcclr=0, ds=0):
    return ins(4, ds, (ifc << 6) | (blk << 5) | (crcclr << 4))


def PULL(ifc=0, blk=1, crcclr=0, ds=0):
    return ins(4, ds, 0x80 | (ifc << 6) | (blk << 5) | (crcclr << 4))


def MOV(dst, op, src, ds=0):
    return ins(5, ds, (dst << 5) | (op << 3) | src)


def FLAG(action, idx, ds=0):
    return ins(6, ds, (action << 5) | idx)


def SYNC(bits, ds=0):
    return ins(6, ds, 0x80 | bits)


def SET(dst, data, ds=0):
    return ins(7, ds, (dst << 5) | data)


# sources / destinations
PINS, X, Y, NULL, DEC, ISR, OSR, CRC = range(8)  # IN sources
O_PINS, O_X, O_Y, O_NULL, O_PINDIRS, O_PC, O_ISR, O_ENC = range(8)
M_PINS, M_X, M_Y, M_ISR, M_OSR, M_PC, M_CRC, M_PINDIRS = range(8)  # MOV dst
S_PINS, S_X, S_Y, S_PINDIRS, S_COND = 0, 1, 2, 4, 5
MS_PINS, MS_X, MS_Y, MS_NULL, MS_ISR, MS_OSR, MS_CRC, MS_STATUS = range(8)  # MOV src

# config registers
R_CLKDIV, R_PINCTRL, R_EXECCTRL, R_SHIFTCTRL, R_LINECTRL = 0, 1, 2, 3, 4
R_CRC_POLY, R_CRC_INIT, R_CRC_CHECK, R_CRC_CTRL, R_TIMER, R_X, R_Y = 5, 6, 7, 8, 9, 10, 11


def pinctrl(out_base=0, set_base=0, set_count=0, side_base=0, side_count=0,
            in_base=0, jmp_pin=0):
    return (out_base | (set_base << 4) | (set_count << 8) | (side_base << 12)
            | (side_count << 16) | (in_base << 20) | (jmp_pin << 24))


def execctrl(wrap_bottom=0, wrap_top=31, start=0, open_drain=0, cond_sel=0):
    return (wrap_bottom | (wrap_top << 8) | (start << 16) | (open_drain << 24)
            | (cond_sel << 25))


def shiftctrl(in_right=0, out_right=0, autopush=0, autopull=0, push_th=0, pull_th=0):
    return (in_right | (out_right << 1) | (autopush << 2) | (autopull << 3)
            | (push_th << 8) | (pull_th << 16))


# ----------------------------------------------------------------------------
# Bit-banged SPI host (mode 0) on ui_in[0]=SCK, ui_in[1]=CS_N, ui_in[2]=MOSI,
# uo_out[0]=MISO. Everything is driven / sampled on clk falling edges.
# ----------------------------------------------------------------------------


class Host:
    def __init__(self, dut, half=4):
        self.dut = dut
        self.half = half
        self.ui = 0x02  # CS_N high
        self.dut.ui_in.value = self.ui

    def _drive(self):
        self.dut.ui_in.value = self.ui

    def set_gpio_in(self, nib):
        """Drive GPIO 8..11 (ui_in[7:4])."""
        self.ui = (self.ui & 0x0F) | ((nib & 0xF) << 4)
        self._drive()

    async def xfer(self, data):
        """Send bytes, return the bytes sampled on MISO (same length)."""
        dut = self.dut
        await FallingEdge(dut.clk)
        self.ui &= ~0x01
        self.ui &= ~0x02  # CS_N low
        self._drive()
        await ClockCycles(dut.clk, self.half, rising=False)
        rx = []
        for byte in data:
            v = 0
            for i in range(7, -1, -1):
                self.ui = (self.ui & ~0x05) | (((byte >> i) & 1) << 2)  # SCK low, MOSI
                self._drive()
                await ClockCycles(dut.clk, self.half, rising=False)
                v = (v << 1) | (int(dut.uo_out.value) & 1)
                self.ui |= 0x01  # SCK high
                self._drive()
                await ClockCycles(dut.clk, self.half, rising=False)
            rx.append(v)
        self.ui &= ~0x01
        self._drive()
        await ClockCycles(dut.clk, self.half, rising=False)
        self.ui |= 0x02  # CS_N high
        self._drive()
        await ClockCycles(dut.clk, 4, rising=False)
        return rx

    async def write_prog(self, a, w):
        await self.xfer([a & 31, (w >> 8) & 0xFF, w & 0xFF])

    async def load(self, words, base=0):
        for i, w in enumerate(words):
            await self.write_prog(base + i, w)

    async def read_prog(self, a):
        r = await self.xfer([0x20 + a, 0, 0])
        return (r[1] << 8) | r[2]

    async def cfg(self, e, r, v):
        await self.xfer([0x40 + (e << 4) + r] + list((v & 0xFFFFFFFF).to_bytes(4, "big")))

    async def push(self, e, v):
        await self.xfer([0x80 + e] + list((v & 0xFFFFFFFF).to_bytes(4, "big")))

    async def pop(self, e):
        r = await self.xfer([0xC0 + e, 0, 0, 0, 0])
        return int.from_bytes(bytes(r[1:5]), "big")

    async def status(self):
        r = await self.xfer([0xE0, 0, 0, 0, 0])
        return int.from_bytes(bytes(r[1:5]), "big")

    async def gpio(self):
        r = await self.xfer([0xE1, 0, 0])
        return (r[1] << 8) | r[2]

    async def control(self, enable, restart=0):
        await self.xfer([0xF0, (enable & 0xF) | ((restart & 0xF) << 4)])

    async def flags(self, v):
        await self.xfer([0xF1, v & 0xFF])


async def setup(dut, half=4):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.uio_in.value = 0
    host = Host(dut, half)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return host


class PinMonitor:
    """Record (cycle, uio_out, uio_oe, uo_out) on every change, sampled on falling edges."""

    def __init__(self, dut):
        self.dut = dut
        self.cycle = 0
        self.log = []
        self.running = True
        cocotb.start_soon(self._run())

    async def _run(self):
        prev = None
        while self.running:
            await FallingEdge(self.dut.clk)
            self.cycle += 1
            cur = (int(self.dut.uio_out.value), int(self.dut.uio_oe.value),
                   int(self.dut.uo_out.value))
            if cur != prev:
                self.log.append((self.cycle,) + cur)
                prev = cur

    def edges(self, bit, field=1):
        """List of (cycle, value) for changes of one bit of a field."""
        out = []
        prev = None
        for ent in self.log:
            v = (ent[field] >> bit) & 1
            if prev is not None and v != prev:
                out.append((ent[0], v))
            prev = v
        return out


def crc_ref(bits, width, poly, init):
    m = (1 << width) - 1
    c = init
    for b in bits:
        fb = ((c >> (width - 1)) & 1) ^ b
        c = (c << 1) & m
        if fb:
            c ^= poly & m
    return c


# ----------------------------------------------------------------------------
# Tests
# ----------------------------------------------------------------------------


@cocotb.test()
async def test_program_memory(dut):
    """(a) write all 32 program words and read them back"""
    host = await setup(dut)
    for a in range(32):
        assert await host.read_prog(a) == 0, "program memory not cleared by reset"
    rnd = random.Random(1)
    words = [rnd.randrange(1 << 16) for _ in range(32)]
    for a, w in enumerate(words):
        await host.write_prog(a, w)
    for a, w in enumerate(words):
        got = await host.read_prog(a)
        assert got == w, f"word {a}: got {got:04x} want {w:04x}"
    # incomplete write is discarded
    await host.xfer([0x05, 0x12])
    assert await host.read_prog(5) == words[5]
    # extra bytes are ignored
    await host.xfer([0x06, 0xAB, 0xCD, 0xEF, 0x01])
    assert await host.read_prog(6) == 0xABCD


@cocotb.test()
async def test_status_reset(dut):
    """(d) STATUS after reset, TX full, flags, enable bits, GPIO read"""
    host = await setup(dut)
    assert await host.status() == 0
    for i in range(4):
        await host.push(2, i)
    st = await host.status()
    assert st == (1 << 10), f"status {st:08x}"
    await host.flags(0x81)
    st = await host.status()
    assert (st >> 16) & 0xFF == 0x81
    assert (int(dut.uo_out.value) >> 1) & 1 == 1, "HOST_IRQ should follow flag 7"
    await host.flags(0x01)
    assert (int(dut.uo_out.value) >> 1) & 1 == 0
    # enable all engines on an empty program: JMP 0 forever (word 0 = JMP always 0)
    await host.control(0xF, 0xF)
    st = await host.status()
    assert st & 0xF == 0xF
    assert (st >> 8) & 0xF == 0, "restart should empty the TX FIFO"
    assert (st >> 12) & 0xF == 0
    await host.control(0)
    # synchronised GPIO levels
    dut.uio_in.value = 0x5A
    host.set_gpio_in(0xC)
    await ClockCycles(dut.clk, 4)
    assert await host.gpio() == 0xC5A


@cocotb.test()
async def test_toggle(dut):
    """(b) SET PINDIRS + SET PINS loop with delays; period follows divider and delays"""
    host = await setup(dut)
    d1, d2, div = 2, 4, 3
    await host.load([
        SET(S_PINDIRS, 1),
        SET(S_PINS, 1, ds=d1),
        SET(S_PINS, 0, ds=d2),
        JMP(0, 1),
    ])
    await host.cfg(0, R_CLKDIV, div << 8)
    await host.cfg(0, R_PINCTRL, pinctrl(set_base=3, set_count=1))
    mon = PinMonitor(dut)
    await host.control(1, 1)
    await ClockCycles(dut.clk, 400)
    assert (int(dut.uio_oe.value) >> 3) & 1 == 1
    assert int(dut.uio_oe.value) == 0x08
    assert (int(dut.uo_out.value) >> 2) & 1 == 1, "E0 running"
    e = mon.edges(3, 1)
    rises = [c for c, v in e if v == 1]
    falls = [c for c, v in e if v == 0 and c > rises[0]]
    assert len(rises) >= 4
    period = div * (3 + d1 + d2)
    for a, b in zip(rises, rises[1:]):
        assert b - a == period, f"period {b - a} want {period}"
    assert falls[0] - rises[0] == div * (1 + d1)
    # wrap instead of JMP: SET PINS 1 / SET PINS 0 with wrap 1..2
    await host.control(0)
    await host.cfg(0, R_EXECCTRL, execctrl(wrap_bottom=1, wrap_top=2))
    mon.log.clear()
    await host.control(1, 1)
    await ClockCycles(dut.clk, 300)
    rises = [c for c, v in mon.edges(3, 1) if v == 1]
    assert len(rises) >= 4
    for a, b in zip(rises, rises[1:]):
        assert b - a == div * (2 + d1 + d2)
    # fractional divider: 2.5 -> average 2.5 clocks per tick
    await host.control(0)
    await host.cfg(0, R_CLKDIV, 0x280)
    await host.cfg(0, R_EXECCTRL, execctrl(wrap_bottom=1, wrap_top=2))
    await host.load([SET(S_PINDIRS, 1), SET(S_PINS, 1), SET(S_PINS, 0)])
    mon.log.clear()
    await host.control(1, 1)
    await ClockCycles(dut.clk, 300)
    rises = [c for c, v in mon.edges(3, 1) if v == 1]
    dut._log.info(f"frac rises {rises[:12]}")
    assert len(rises) >= 10
    for a, b in zip(rises, rises[1:]):
        assert b - a == 5  # 2 ticks = 5 clocks exactly
    await host.control(0)
    mon.running = False


@cocotb.test()
async def test_fifo_paths(dut):
    """(c) TX FIFO -> OUT PINS with autopull; IN PINS -> RX FIFO with autopush"""
    host = await setup(dut)
    # E0 at 0..1: MOV PINDIRS ~NULL ; OUT PINS 8 [3] (wrap 1..1)
    # E1 at 4..5: IN PINS 4 ; IN X 4 (autopush 8)
    await host.load([MOV(M_PINDIRS, 1, MS_NULL), OUT(O_PINS, 8, ds=3)], 0)
    await host.load([IN(PINS, 4), IN(X, 4)], 4)
    await host.cfg(0, R_SHIFTCTRL, shiftctrl(out_right=1, autopull=1, pull_th=0))
    await host.cfg(0, R_EXECCTRL, execctrl(wrap_bottom=1, wrap_top=1))
    await host.cfg(0, R_CLKDIV, 4 << 8)
    await host.cfg(1, R_PINCTRL, pinctrl(in_base=8))
    await host.cfg(1, R_EXECCTRL, execctrl(wrap_bottom=4, wrap_top=5, start=4))
    await host.cfg(1, R_SHIFTCTRL, shiftctrl(autopush=1, push_th=8))
    await host.cfg(1, R_X, 0x3)
    mon = PinMonitor(dut)
    await host.control(1, 1)
    await ClockCycles(dut.clk, 50)
    st = await host.status()
    assert (st >> 12) & 1 == 1, "E0 should stall on empty TX FIFO"
    assert (int(dut.uo_out.value) >> 3) & 1 == 1, "uo_out[3] any engine stalled"
    assert (int(dut.uo_out.value) >> 2) & 1 == 0
    await host.push(0, 0x44332211)
    await host.push(0, 0x000000A5)
    await ClockCycles(dut.clk, 400)
    vals = []
    for ent in mon.log:
        if ent[2] == 0xFF and (not vals or vals[-1] != ent[1]):
            vals.append(ent[1])
    assert vals == [0x00, 0x11, 0x22, 0x33, 0x44, 0xA5, 0x00], [hex(v) for v in vals]
    assert int(dut.uo_out.value) >> 4 == 0  # GPIO 8..11 outputs: pin_out bits were 0
    mon.running = False

    # IN path
    host.set_gpio_in(0xA)
    await ClockCycles(dut.clk, 5)
    await host.control(2, 2)
    await ClockCycles(dut.clk, 60)
    st = await host.status()
    assert (st >> 5) & 1 == 1, "E1 RX not empty"
    assert (int(dut.uo_out.value) >> 1) & 1 == 1, "HOST_IRQ"
    assert (st >> 13) & 1 == 1, "E1 stalled on full RX FIFO"
    for _ in range(4):
        assert await host.pop(1) == 0xA3
    await host.control(0)
    assert await host.pop(1) in (0xA3, 0)
    while (await host.status() >> 5) & 1:
        await host.pop(1)
    assert await host.pop(1) == 0, "pop of empty FIFO returns 0"
    assert (int(dut.uo_out.value) >> 1) & 1 == 0
    # IN_RIGHT: new bits at the top
    await host.cfg(1, R_SHIFTCTRL, shiftctrl(in_right=1, autopush=1, push_th=8))
    await host.control(2, 2)
    await ClockCycles(dut.clk, 40)
    await host.control(0)
    assert await host.pop(1) == 0x3A000000


@cocotb.test()
async def test_jmp_xdec_and_mov(dut):
    """JMP X-- loop count, MOV ISR from X, PUSH"""
    host = await setup(dut)
    await host.load([
        SET(S_PINDIRS, 1),
        SET(S_PINS, 1),        # 1
        SET(S_PINS, 0),        # 2
        JMP(2, 1),             # 3: X-- loop
        MOV(M_ISR, 0, MS_X),      # 4
        PUSH(),                # 5
        MOV(M_ISR, 2, MS_Y),      # 6: bit-reverse Y
        PUSH(),                # 7
        JMP(0, 8),             # 8: stop
    ])
    await host.cfg(0, R_PINCTRL, pinctrl(set_base=0, set_count=1))
    await host.cfg(0, R_X, 3)
    await host.cfg(0, R_Y, 0x1)
    mon = PinMonitor(dut)
    await host.control(1, 1)
    await ClockCycles(dut.clk, 100)
    rises = [c for c, v in mon.edges(0, 1) if v == 1]
    assert len(rises) == 4, rises
    assert await host.pop(0) == 0xFFFFFFFF
    assert await host.pop(0) == 0x80000000
    mon.running = False


@cocotb.test()
async def test_wait_gpio_and_timeout(dut):
    """WAIT on GPIO driven through ui_in[7:4]; WAIT timeout"""
    host = await setup(dut)
    await host.load([
        SET(S_PINDIRS, 1),
        WAIT(1, 0, 9),         # wait GPIO 9 (ui_in[5]) high
        SET(S_PINS, 1),
        JMP(0, 3),
    ])
    await host.cfg(0, R_PINCTRL, pinctrl(set_base=1, set_count=1))
    await host.control(1, 1)
    await ClockCycles(dut.clk, 50)
    assert int(dut.uio_out.value) == 0
    st = await host.status()
    assert (st >> 12) & 1 == 1
    host.set_gpio_in(0x2)
    await ClockCycles(dut.clk, 10)
    assert int(dut.uio_out.value) == 0x02
    assert (await host.status() >> 12) & 1 == 0
    host.set_gpio_in(0)
    # timeout: 5 stalled ticks then the WAIT executes, timeout flag set
    await host.control(0)
    await host.cfg(0, R_TIMER, 5)
    await host.cfg(0, R_CLKDIV, 10 << 8)
    await host.control(0, 1)
    mon = PinMonitor(dut)
    await host.control(1, 1)
    await ClockCycles(dut.clk, 200)
    st = await host.status()
    assert (st >> 24) & 1 == 1, f"timeout flag {st:08x}"
    assert int(dut.uio_out.value) == 0x02
    oe = [c for c, v in mon.edges(1, 2) if v == 1][0]   # SET PINDIRS (tick 1)
    hi = [c for c, v in mon.edges(1, 1) if v == 1][0]   # SET PINS (tick 8)
    # tick1 SET PINDIRS, tick2..6 WAIT stalls (5), tick7 WAIT times out, tick8 SET PINS
    assert hi - oe == 7 * 10, hi - oe
    mon.running = False


@cocotb.test()
async def test_flags(dut):
    """FLAG wait/clear released by host; FLAG set from another engine; HOST_IRQ"""
    host = await setup(dut)
    await host.load([
        SET(S_PINDIRS, 1),
        FLAG(2, 2),            # wait flag 2, then clear it
        SET(S_PINS, 1),
        FLAG(2, 3),            # wait flag 3 (from E1)
        SET(S_PINS, 0),
        JMP(0, 5),
        # E1 at 6
        FLAG(0, 3, ds=10),
        FLAG(0, 5),
        JMP(0, 8),
    ])
    await host.cfg(0, R_PINCTRL, pinctrl(set_base=4, set_count=1))
    await host.cfg(1, R_EXECCTRL, execctrl(start=6))
    await host.control(1, 1)
    await ClockCycles(dut.clk, 30)
    assert int(dut.uio_out.value) == 0
    assert (int(dut.uo_out.value) >> 3) & 1 == 1
    await host.flags(0x04)
    await ClockCycles(dut.clk, 5)
    assert int(dut.uio_out.value) == 0x10
    st = await host.status()
    assert (st >> 16) & 0xFF == 0, "flag 2 cleared by the engine"
    await host.control(3, 2)
    await ClockCycles(dut.clk, 40)
    assert int(dut.uio_out.value) == 0
    st = await host.status()
    assert (st >> 16) & 0xFF == 0x20, f"{st:08x}"
    assert (int(dut.uo_out.value) >> 1) & 1 == 1, "HOST_IRQ from flag 5"


@cocotb.test()
async def test_open_drain_and_priority(dut):
    """open-drain output; highest engine wins a pin; GPIO 8..11 on uo_out[7:4]"""
    host = await setup(dut)
    await host.load([
        SET(S_PINDIRS, 0x3),
        SET(S_PINS, 0x2),
        JMP(0, 2),
        # E1 at 3: drive GPIO 1 and GPIO 9 high
        SET(S_PINDIRS, 0x1),
        SET(S_PINS, 0x1),
        JMP(0, 5),
    ])
    await host.cfg(0, R_PINCTRL, pinctrl(set_base=0, set_count=2))
    await host.cfg(0, R_EXECCTRL, execctrl(open_drain=1))
    await host.control(1, 1)
    await ClockCycles(dut.clk, 20)
    # pin0 = 0 -> driven low; pin1 = 1 -> released
    assert int(dut.uio_oe.value) == 0x01
    assert int(dut.uio_out.value) == 0x00
    await host.cfg(1, R_PINCTRL, pinctrl(set_base=1, set_count=1))
    await host.cfg(1, R_EXECCTRL, execctrl(start=3))
    await host.control(3, 2)
    await ClockCycles(dut.clk, 20)
    assert int(dut.uio_oe.value) == 0x03
    assert int(dut.uio_out.value) == 0x02
    await host.control(3, 0)
    await host.cfg(1, R_PINCTRL, pinctrl(set_base=9, set_count=1))
    await host.control(3, 2)
    await ClockCycles(dut.clk, 20)
    assert int(dut.uio_oe.value) == 0x01
    assert int(dut.uo_out.value) >> 4 == 0x2
    # disabled engines keep driving
    await host.control(0)
    await ClockCycles(dut.clk, 5)
    assert int(dut.uo_out.value) >> 4 == 0x2
    assert int(dut.uio_oe.value) == 0x01


@cocotb.test()
async def test_crc16(dut):
    """CRC-16/CCITT (poly 0x1021, init 0xFFFF) over OSR bits, MSB first, checked via COND"""
    host = await setup(dut)
    data = [0x31323334, 0x35363738]
    await host.load([
        PULL(),                 # 0
        OUT(O_NULL, 8),         # 1
        OUT(O_NULL, 8),         # 2
        OUT(O_NULL, 4),         # 3
        OUT(O_NULL, 3),         # 4
        OUT(O_NULL, 1),         # 5
        OUT(O_NULL, 8),         # 6
        JMP(2, 0),              # 7: X-- -> second word
        MOV(M_ISR, 0, MS_CRC),     # 8
        PUSH(),                 # 9
        JMP(6, 12),             # 10: COND (CRC == CHECK)
        JMP(0, 13),             # 11
        SET(S_X, 1),            # 12
        MOV(M_ISR, 0, MS_X),       # 13
        PUSH(),                 # 14
        JMP(0, 15),             # 15
    ])
    bits = []
    for w in data:
        bits += [(w >> (31 - i)) & 1 for i in range(32)]
    expect = crc_ref(bits, 16, 0x1021, 0xFFFF)
    await host.cfg(0, R_CRC_POLY, 0x1021)
    await host.cfg(0, R_CRC_INIT, 0xFFFF)
    await host.cfg(0, R_CRC_CHECK, expect | 0xABCD0000)   # masked compare
    await host.cfg(0, R_CRC_CTRL, 15 | (1 << 8) | (1 << 9))
    await host.cfg(0, R_EXECCTRL, execctrl(cond_sel=2))
    await host.cfg(0, R_X, 1)
    await host.control(0, 1)
    for w in data:
        await host.push(0, w)
    await host.control(1)
    await ClockCycles(dut.clk, 100)
    got = await host.pop(0)
    assert got == expect, f"crc {got:04x} want {expect:04x}"
    assert await host.pop(0) == 1, "COND CRC==CHECK"


@cocotb.test()
async def test_crc_engine0_only(dut):
    """Engines 1-3 have no CRC unit: CRC reads 0, MOV CRC is ignored and CRC_OK is false"""
    host = await setup(dut)
    await host.load([
        PULL(),                 # 0
        OUT(O_NULL, 8),         # 1: feeds the CRC on engine 0 only
        MOV(M_ISR, 0, MS_CRC),  # 2
        PUSH(),                 # 3
        JMP(6, 6),              # 4: COND (CRC == CHECK)
        JMP(0, 7),              # 5
        SET(S_X, 1),            # 6
        MOV(M_ISR, 0, MS_X),    # 7
        PUSH(),                 # 8
        JMP(0, 9),              # 9
    ])
    for e in range(4):
        await host.cfg(e, R_CRC_POLY, 0x1021)
        await host.cfg(e, R_CRC_INIT, 0x1234)
        await host.cfg(e, R_CRC_CHECK, 0x1234)   # a CRC that never updates would match
        await host.cfg(e, R_CRC_CTRL, 15 | (0 << 8) | (0 << 9))   # enable off: CRC stays at init
        await host.cfg(e, R_EXECCTRL, execctrl(cond_sel=2))
        await host.cfg(e, R_X, 0)
    await host.control(0, 0xF)
    for e in range(4):
        await host.push(e, 0x55000000)
    await host.control(0xF)
    await ClockCycles(dut.clk, 100)
    assert await host.pop(0) == 0x1234, "engine 0 CRC = init"
    assert await host.pop(0) == 1, "engine 0 CRC_OK"
    for e in (1, 2, 3):
        assert await host.pop(e) == 0, f"engine {e} CRC reads 0"
        assert await host.pop(e) == 0, f"engine {e} CRC_OK is false"


@cocotb.test()
async def test_crc5_in(dut):
    """CRC5-USB style (poly 0x05, init 0x1F) over IN PINS bits (SRC = 0)"""
    host = await setup(dut)
    await host.load([
        IN(PINS, 3),            # 0: GPIO 8,9,10
        IN(PINS, 1),            # 1
        MOV(M_ISR, 0, MS_CRC),     # 2
        PUSH(),                 # 3
        JMP(0, 4),
    ])
    await host.cfg(0, R_PINCTRL, pinctrl(in_base=8))
    await host.cfg(0, R_CRC_POLY, 0x05)
    await host.cfg(0, R_CRC_INIT, 0x1F)
    await host.cfg(0, R_CRC_CTRL, 4 | (1 << 9))
    host.set_gpio_in(0b1101)
    await ClockCycles(dut.clk, 5)
    await host.control(1, 1)
    await ClockCycles(dut.clk, 40)
    bits = [1, 0, 1] + [1]   # data bit 0 first: GPIO8=1, GPIO9=0, GPIO10=1 ; then GPIO8
    expect = crc_ref(bits, 5, 0x05, 0x1F)
    got = await host.pop(0)
    assert got == expect, f"crc5 {got:02x} want {expect:02x}"


@cocotb.test()
async def test_enc_nrzi_stuff_sideset(dut):
    """ENC with NRZI + bit stuffing (len 6), side-set strobe, autopull from TX"""
    host = await setup(dut)
    await host.load([
        SET(S_PINDIRS, 0x3),
        OUT(O_ENC, 1, ds=0x10),   # side 1
        OUT(O_ENC, 1, ds=0x00),   # side 0
    ])
    await host.cfg(0, R_PINCTRL, pinctrl(out_base=2, set_base=2, set_count=2,
                                         side_base=3, side_count=1))
    await host.cfg(0, R_EXECCTRL, execctrl(wrap_bottom=1, wrap_top=2))
    await host.cfg(0, R_SHIFTCTRL, shiftctrl(out_right=1, autopull=1, pull_th=16))
    await host.cfg(0, R_LINECTRL, 1 | 2 | (6 << 4))
    await host.cfg(0, R_CLKDIV, 4 << 8)
    word = 0x0000BF7E   # 16 bits LSB first: 0111 1110 1111 1101
    await host.control(0, 1)
    await host.push(0, word)
    mon = PinMonitor(dut)
    await host.control(1)
    await ClockCycles(dut.clk, 400)
    # sample data pin at every strobe change
    got = []
    prev = 0
    for ent in mon.log:
        s = (ent[1] >> 3) & 1
        if s != prev:
            got.append((ent[1] >> 2) & 1)
            prev = s
    # model
    exp = []
    run, pin = 0, 0
    data = [(word >> i) & 1 for i in range(16)]
    while True:
        if run == 6:
            v, run = 0, 0
        elif data:
            b = data.pop(0)
            run = run + 1 if b else 0
            v = b
        else:
            break
        pin = pin if v else 1 - pin
        exp.append(pin)
    # the final attempt stalls on the empty TX FIFO but still applies its side-set,
    # giving one more strobe edge with the data pin unchanged
    assert got == exp + [exp[-1]], f"{got} != {exp}"
    mon.running = False


@cocotb.test()
async def test_dec_nrzi_stuff(dut):
    """DEC with NRZI + stuffing; input bits driven on GPIO 8 synchronised to a side-set strobe"""
    host = await setup(dut)
    await host.load([
        SET(S_PINDIRS, 0x1),
        IN(DEC, 1, ds=0x10),   # side 1
        IN(DEC, 1, ds=0x00),   # side 0
    ])
    await host.cfg(0, R_PINCTRL, pinctrl(in_base=8, set_base=0, set_count=1,
                                         side_base=0, side_count=1))
    await host.cfg(0, R_EXECCTRL, execctrl(wrap_bottom=1, wrap_top=2))
    await host.cfg(0, R_SHIFTCTRL, shiftctrl(in_right=1, autopush=1, push_th=8))
    await host.cfg(0, R_LINECTRL, 1 | 2 | (6 << 4))
    await host.cfg(0, R_CLKDIV, 16 << 8)
    # line levels (NRZI encoded, with a stuffed bit after six 1s)
    payload = [1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1]
    line = []
    lvl, run = 0, 0
    for b in payload:
        if b:
            run += 1
        else:
            run = 0
        lvl = lvl if b else 1 - lvl
        line.append(lvl)
        if run == 6:
            lvl = 1 - lvl
            line.append(lvl)
            run = 0
    line += [lvl] * 8
    await host.control(1, 1)
    # drive the next line level after each strobe change
    idx = 0
    prev = 0
    host.set_gpio_in(line[0])
    for _ in range(2000):
        await FallingEdge(dut.clk)
        s = int(dut.uio_out.value) & 1
        if s != prev:
            prev = s
            idx += 1
            if idx < len(line):
                host.set_gpio_in(line[idx])
            else:
                break
    await host.control(0)
    w0 = await host.pop(0)
    w1 = await host.pop(0)
    # first decoded bit compares against last = 0 (reset)
    exp_bits = payload + [1] * 8
    def word(bits):
        v = 0
        for i, b in enumerate(bits):
            v |= b << (24 + i)
        return v
    assert w0 == word(exp_bits[0:8]), f"{w0:08x} {word(exp_bits[0:8]):08x}"
    assert w1 == word(exp_bits[8:16]), f"{w1:08x} {word(exp_bits[8:16]):08x}"


@cocotb.test()
async def test_misc_ops(dut):
    """PULL noblock (OSR = X), OUT X / OUT PC, SET COND_SEL + JMP COND, MOV PC, PUSH iffull"""
    host = await setup(dut)
    prog = [0] * 32
    prog[0] = PULL(blk=0)            # TX empty -> OSR = X
    prog[1] = MOV(M_ISR, 0, MS_OSR)
    prog[2] = PUSH()
    prog[3] = OUT(O_X, 8)            # X = OSR[31:24]
    prog[4] = MOV(M_ISR, 0, MS_X)
    prog[5] = PUSH()
    prog[6] = OUT(O_PC, 8)           # PC = 0x34 & 31 = 20
    prog[7] = JMP(0, 7)
    prog[20] = SET(S_X, 5)
    prog[21] = MOV(M_ISR, 0, MS_X)
    prog[22] = PUSH()
    prog[23] = SET(S_COND, 7)        # COND = X[0]
    prog[24] = JMP(6, 26)
    prog[25] = JMP(0, 25)
    prog[26] = MOV(M_PC, 0, MS_Y)    # Y = 28
    prog[27] = JMP(0, 27)
    prog[28] = IN(Y, 5)
    prog[29] = PUSH(ifc=1)           # ISR count 5 < 32: no-op
    prog[30] = PUSH()
    prog[31] = JMP(0, 31)
    await host.load(prog)
    await host.cfg(0, R_X, 0x12345678)
    await host.cfg(0, R_Y, 28)
    await host.control(1, 1)
    await ClockCycles(dut.clk, 100)
    got = [await host.pop(0) for _ in range(4)]
    assert got == [0x12345678, 0x12, 5, 28], [hex(v) for v in got]
    st = await host.status()
    assert (st >> 12) & 1 == 0
    assert (int(dut.uo_out.value) >> 2) & 1 == 1
