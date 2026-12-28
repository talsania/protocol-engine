# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""Reference model tests (docs/isa.md sections 5-10), at engine-tick granularity."""
import os

import pytest

import peasm
from pemodel import FIFO_DEPTH, Engine, Shared, bitrev32, pin_fabric

SW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROGRAMS = os.path.join(SW, "programs")


def load_file(name, shared=None, index=0):
    e = Engine(shared or Shared(), index)
    e.load(peasm.assemble_file(os.path.join(PROGRAMS, name)))
    e.start()
    return e


def make(src, gpio_in=0, shared=None):
    e = Engine(shared or Shared(gpio_in))
    e.load(peasm.assemble(src))
    e.start()
    return e


def runs(levels):
    """Run-length encode a list -> [(value, length), ...]."""
    out = []
    for v in levels:
        if out and out[-1][0] == v:
            out[-1][1] += 1
        else:
            out.append([v, 1])
    return [tuple(r) for r in out]


# ------------------------------------------------------------- UART TX -----
def test_uart_tx_waveform():
    e = load_file("uart_tx.pe")
    for b in (0xA5, 0x3C):
        assert e.push_tx(b)
    trace = e.run(250, lambda e: (e.pin_out & 1, e.pin_dir & 1))
    # driver enabled from tick 1 (index 1) with the line already high
    assert trace[0] == (1, 0) and all(d == 1 for _, d in trace[1:])
    levels = [v for v, _ in trace]
    # tick index 3: start bit begins (set pins / set pindirs / wait first)
    assert levels[:3] == [1, 1, 1]
    for k, byte in enumerate((0xA5, 0x3C)):
        start = 3 + k * 80                 # 10 bits x 8 ticks, back to back
        frame = [0] + [(byte >> i) & 1 for i in range(8)] + [1]
        for bit, want in enumerate(frame):
            seg = levels[start + 8 * bit: start + 8 * bit + 8]
            assert seg == [want] * 8, (hex(byte), bit, seg)
    # FIFO now empty: line stays idle high, engine stalled on the WAIT
    assert all(v == 1 for v in levels[163:])
    assert e.stalled and e.pc == 2


def test_uart_tx_per_bit_tick_counts():
    e = load_file("uart_tx.pe")
    e.push_tx(0x55)                       # alternating bits -> every bit is its own run
    levels = e.run(200, lambda e: e.pin_out & 1)
    r = runs(levels)
    assert r[0] == (1, 3)
    assert [n for _, n in r[1:10]] == [8] * 9      # start + 8 data bits
    assert [v for v, _ in r[1:10]] == [0, 1, 0, 1, 0, 1, 0, 1, 0]
    assert r[10][0] == 1 and r[10][1] >= 8         # stop bit and idle


# ------------------------------------------------------------- UART RX -----
def uart_wave(bytes_, ticks_per_bit=8, lead=13, gap=5):
    w = [1] * lead
    for b in bytes_:
        for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
            w += [bit] * ticks_per_bit
        w += [1] * gap
    return w + [1] * 40


@pytest.mark.parametrize("lead", [3, 13, 20])
def test_uart_rx(lead):
    data = [0x5A, 0x00, 0xFF, 0x81]
    wave = uart_wave(data, lead=lead)
    t = [0]
    sh = Shared(gpio_in=lambda: wave[min(t[0], len(wave) - 1)])
    e = load_file("uart_rx.pe", sh)
    got = []
    while t[0] < len(wave):
        e.tick()
        t[0] += 1
        while e.rx:
            got.append(e.pop_rx())
    assert got == data


def test_uart_tx_to_rx_loopback():
    sh = Shared()
    tx = load_file("uart_tx.pe", sh, 0)
    rx_sh = Shared(gpio_in=lambda: tx.pin_out & 1)
    rx = load_file("uart_rx.pe", rx_sh, 1)
    msg = [0x48, 0x69, 0x21, 0x0A]
    pending = list(msg)
    got = []
    for _ in range(600):
        while pending and len(tx.tx) < FIFO_DEPTH:
            tx.push_tx(pending.pop(0))
        tx.tick()
        rx.tick()
        while rx.rx:
            got.append(rx.pop_rx())
    assert got == msg


# ------------------------------------------------------------- SPI ---------
class SpiSlave:
    """Mode 0 slave: drives MISO MSB first from CS_N falling, shifts on SCK
    falling edges, samples MOSI on SCK rising edges."""

    def __init__(self, tx_bytes):
        self.tx = list(tx_bytes)
        self.rx = []
        self.sck = 0
        self.cs = 1
        self.miso = 0
        self.bits = []
        self.cur = 0
        self.edges = []

    def observe(self, pins):
        sck, mosi, cs = pins & 1, (pins >> 1) & 1, (pins >> 3) & 1
        if self.cs and not cs:
            self.cur = self.tx.pop(0) if self.tx else 0
            self.idx = 7
            self.bits = []
            self.miso = (self.cur >> 7) & 1
        elif not cs and self.sck and not sck:
            self.idx -= 1
            if self.idx >= 0:
                self.miso = (self.cur >> self.idx) & 1
        if not cs and not self.sck and sck:
            self.bits.append(mosi)
            self.edges.append("r")
        if not self.cs and cs:
            v = 0
            for b in self.bits:
                v = (v << 1) | b
            self.rx.append((v, len(self.bits)))
        self.sck, self.cs = sck, cs


def test_spi_master_mode0():
    slave = SpiSlave([0xC3, 0x5A])
    sh = Shared(gpio_in=lambda: slave.miso << 2)
    e = load_file("spi_master_mode0.pe", sh)
    for b in (0x96, 0x0F):
        e.push_tx(b << 24)
    sck_trace = []
    for _ in range(120):
        e.tick()
        slave.observe(e.pin_out)
        sck_trace.append((e.pin_out & 1, (e.pin_out >> 1) & 1, (e.pin_out >> 3) & 1))
    assert e.pin_dir & 0xF == 0b1011
    assert slave.rx == [(0x96, 8), (0x0F, 8)]
    assert [e.pop_rx(), e.pop_rx()] == [0xC3, 0x5A]
    # SCK: low when CS_N high; 8 pulses of 2 ticks high / 2 low per byte
    first_cs_low = next(i for i, (_, _, cs) in enumerate(sck_trace) if cs == 0)
    seg = [s for s, _, _ in sck_trace[first_cs_low:first_cs_low + 2 + 32]]
    assert seg == [0, 0] + [0, 0, 1, 1] * 8
    # MOSI during the first byte: value at each SCK rising edge is the MSB-first bit
    mosi_at_rise = [sck_trace[i][1] for i in range(1, len(sck_trace))
                    if sck_trace[i][0] and not sck_trace[i - 1][0]][:8]
    assert mosi_at_rise == [(0x96 >> (7 - i)) & 1 for i in range(8)]
    assert all(s == 0 for s, _, cs in sck_trace if cs == 1)


# ------------------------------------------------------------- I2C ---------
def test_i2c_master_byte_write_ack():
    """Open-drain bus with pull-ups; a slave ACKs by pulling SDA low on the 9th clock."""
    state = {"ack_low": False}
    eng = {}

    def bus():
        e = eng["e"]
        oe, val = pin_fabric([e])
        sda = 0 if (oe & 1) else 1
        if state["ack_low"]:
            sda = 0
        scl = 0 if (oe & 2) else 1
        return sda | scl << 1

    sh = Shared(gpio_in=bus)
    e = load_file("i2c_master.pe", sh)
    eng["e"] = e
    assert e.open_drain == 1
    e.push_tx(0xA6 << 24)
    trace = []
    falls = 0
    prev = bus()
    for _ in range(200):
        e.tick()
        cur = bus()
        # count SCL falling edges after START; release ACK after the 9th clock
        if (prev >> 1) & 1 and not (cur >> 1) & 1:
            falls += 1
            state["ack_low"] = falls == 9      # ACK slot: between fall 9 and 10
        prev = bus()
        trace.append(prev)
    sda = [v & 1 for v in trace]
    scl = [(v >> 1) & 1 for v in trace]
    # START: SDA falls while SCL high
    i = next(i for i in range(1, len(trace)) if sda[i - 1] and not sda[i])
    assert scl[i] == 1 and scl[i - 1] == 1
    # data bits sampled at SCL rising edges, MSB first
    rises = [k for k in range(i, len(trace)) if scl[k] and not scl[k - 1]]
    assert [sda[k] for k in rises[:8]] == [(0xA6 >> (7 - b)) & 1 for b in range(8)]
    assert e.pop_rx() == 0                 # ACK
    # STOP: last SDA rise happens while SCL high, bus idle afterwards
    j = max(k for k in range(1, len(trace)) if sda[k] and not sda[k - 1])
    assert scl[j] == 1 and scl[j - 1] == 1
    assert trace[-1] == 0b11


def test_i2c_nack():
    def bus():
        oe, _ = pin_fabric([e])
        return (0 if oe & 1 else 1) | (0 if oe & 2 else 1) << 1
    sh = Shared(gpio_in=bus)
    e = load_file("i2c_master.pe", sh)
    e.push_tx(0x12 << 24)
    e.run(200)
    assert len(e.rx) == 1 and e.pop_rx() == 1


# ------------------------------------------------------------- NRZI / USB --
def test_nrzi_stuffing_0xff():
    e = load_file("usb_ls_tx_nrzi.pe")
    e.push_tx(0xFF)
    levels = e.run(2 + 4 * 9 + 8, lambda e: e.pin_out & 1)
    bit_levels = [levels[2 + 4 * k] for k in range(9)]
    # 6 ones (no toggle), stuffed 0 (toggle), 2 more ones (hold)
    assert bit_levels == [1, 1, 1, 1, 1, 1, 0, 0, 0]
    for k in range(9):                      # each line bit lasts 4 ticks
        assert levels[2 + 4 * k: 2 + 4 * k + 4] == [bit_levels[k]] * 4
    assert e.stalled and e.osr_count == 8   # FIFO empty: autopull stalls
    assert (e.engine_status() >> 17) & 31 == 2


def test_nrzi_zero_byte_toggles():
    e = load_file("usb_ls_tx_nrzi.pe")
    e.push_tx(0x00)
    levels = e.run(2 + 32, lambda e: e.pin_out & 1)
    assert [levels[2 + 4 * k] for k in range(8)] == [0, 1, 0, 1, 0, 1, 0, 1]


def test_stuffing_without_nrzi():
    e = make("""
        .config out_right 1, autopull 1, pull_thresh 8, stuff_en 1, stuff_len 3
        .config set_base 0, set_count 1
        out enc
    """)
    e.push_tx(0b1111)
    assert e.run(9, lambda e: e.pin_out & 1) == [1, 1, 1, 0, 1, 0, 0, 0, 0]


def test_enc_dec_loopback():
    """Engine 0 encodes (NRZI + stuffing) on GPIO 0, engine 1 decodes it."""
    sh = Shared()
    tx = load_file("usb_ls_tx_nrzi.pe", sh, 0)
    rx = Engine(Shared(gpio_in=lambda: tx.pin_out & 1), 1)
    rx.load(peasm.assemble("""
        .config in_base 0, in_right 1, autopush 1, push_thresh 8
        .config nrzi 1, stuff_en 1, stuff_len 6
                sync line   [3]     ; last = idle level, sample 2 ticks into each bit
        .wrap_target
                in dec      [3]
        .wrap
    """))
    rx.start()
    data = [0xFF, 0x3F, 0x00, 0xA5]
    pending = list(data)
    got = []
    for _ in range(2 + 4 * 40):
        while pending and len(tx.tx) < FIFO_DEPTH:
            tx.push_tx(pending.pop(0))
        tx.tick()
        rx.tick()
        while rx.rx:
            got.append(rx.pop_rx() >> 24)
    assert got == data


# ------------------------------------------------------------- CRC ---------
def crc_reflected(data, width, poly_reflected, init, nbits=8):
    """Independent textbook LSB-first CRC (reflected register)."""
    crc = init
    for v in data:
        for i in range(nbits):
            b = (v >> i) & 1
            if (crc ^ b) & 1:
                crc = (crc >> 1) ^ poly_reflected
            else:
                crc >>= 1
    return crc


def rev(v, w):
    return int(f"{v:0{w}b}"[::-1], 2)


def test_independent_crc_check_values():
    assert crc_reflected(b"123456789", 16, 0xA001, 0xFFFF) ^ 0xFFFF == 0xB4C8   # CRC-16/USB
    assert crc_reflected(b"123456789", 5, 0x14, 0x1F) ^ 0x1F == 0x19            # CRC-5/USB


CRC_PROG = """
    .config out_right 1, autopull 1, pull_thresh {n}
    .config crc_poly {poly}, crc_init {init}, crc_width {w}, crc_src out, crc_enable 1
            set x, {count}
    loop:   out null, {n}
            jmp x--, loop
            mov isr, crc
            push
    end:    jmp end
"""


def run_crc_out(data, w, poly, init, n=8):
    e = make(CRC_PROG.format(n=n, poly=poly, init=init, w=w, count=len(data) - 1))
    pending = list(data)
    for _ in range(2000):
        while pending and len(e.tx) < FIFO_DEPTH:
            e.push_tx(pending.pop(0))
        e.tick()
        if e.rx:
            return e.pop_rx()
    raise AssertionError("no result")


@pytest.mark.parametrize("data", [b"123456789", b"\x00", b"\x01\x02\x03\x04", bytes(range(0, 200, 7))])
def test_crc16_usb_out(data):
    r = run_crc_out(data, 16, 0x8005, 0xFFFF)
    assert rev(r, 16) == crc_reflected(data, 16, 0xA001, 0xFFFF)
    if data == b"123456789":
        assert rev(r, 16) ^ 0xFFFF == 0xB4C8


@pytest.mark.parametrize("data", [b"123456789", b"\xff\x00", b"\x5a"])
def test_crc5_usb_out(data):
    r = run_crc_out(data, 5, 0x05, 0x1F)
    assert r < 32
    assert rev(r, 5) == crc_reflected(data, 5, 0x14, 0x1F)
    if data == b"123456789":
        assert rev(r, 5) ^ 0x1F == 0x19


@pytest.mark.parametrize("addr,endp", [(0, 0), (0x15, 0xE), (0x3A, 0xA), (0x70, 0x4)])
def test_crc5_usb_token_11_bits(addr, endp):
    """11-bit token field (7-bit address, 4-bit endpoint, LSB first), 1 bit per OUT."""
    v = addr | endp << 7
    e = make(CRC_PROG.format(n=1, poly=5, init=0x1F, w=5, count=10).replace(
        "pull_thresh 1", "pull_thresh 32"))
    e.push_tx(v)
    e.run(100)
    r = e.pop_rx()
    assert rev(r, 5) == crc_reflected([v], 5, 0x14, 0x1F, nbits=11)


def test_crc_out_msb_first_order():
    """OUT_RIGHT = 0: bits leave from OSR[31]; CRC-16/XMODEM style (non-reflected)."""
    e = make("""
        .config out_right 0, autopull 1, pull_thresh 8
        .config crc_poly 0x1021, crc_init 0, crc_width 16, crc_src 1, crc_enable 1
            set x, 8
        l:  out null, 8
            jmp x--, l
            in crc, 16
            push
        e:  jmp e
    """)
    pending = list(b"123456789")
    for _ in range(500):
        while pending and len(e.tx) < FIFO_DEPTH:
            e.push_tx(pending.pop(0) << 24)
        e.tick()
    assert e.pop_rx() == 0x31C3            # CRC-16/XMODEM check value


def test_crc_in_side_and_cond():
    """SRC = 0: bits entering the ISR (IN pins, data bit 0 first); COND 2 compares
    with CRC_CHECK; n > 8 does not update; crcclr reloads CRC_INIT."""
    data = list(b"\x31\x32\x33")
    t = [0]
    sh = Shared(gpio_in=lambda: data[min(t[0], 2)])
    good = crc_reflected(bytes(data), 16, 0xA001, 0xFFFF)
    e = make(f"""
        .config in_base 0, in_right 0, cond_sel crc_ok
        .config crc_poly 0x8005, crc_init 0xFFFF, crc_check {rev(good, 16)}, crc_width 16, crc_enable 1
            in pins, 8
            in pins, 8
            in pins, 8
            in x, 16            ; n > 8: no CRC update
            jmp cond, ok
            push
        ok: mov isr, crc
            push crcclr
            mov isr, crc
            push
        e:  jmp e
    """, shared=sh)
    e.x = 0xDEAD
    for _ in range(3):
        e.tick()
        t[0] += 1
    e.run(20)
    assert len(e.rx) == 2
    assert rev(e.pop_rx(), 16) == good
    assert e.pop_rx() == 0xFFFF


def test_crc_dec_data_bits_only():
    """DEC feeds decoded data bits (not stuff bits) into the CRC."""
    e = Engine(Shared(), 0)
    e.load(peasm.assemble("""
        .config in_base 0, stuff_en 1, stuff_len 6
        .config crc_poly 0x05, crc_init 0x1F, crc_width 5, crc_src in, crc_enable 1
        .config push_thresh 32
        in dec
    """))
    e.start()
    bits = [1] * 6 + [0] + [1, 0, 1]        # stuff bit after six 1s
    for b in bits:
        e.shared.gpio_in = b
        e.tick()
    assert e.isr_count == 9
    e2 = Engine(Shared(), 0)
    e2.regs[5], e2.regs[8], e2.crc = 0x05, 4 | 1 << 9, 0x1F
    for b in [1] * 6 + [1, 0, 1]:
        e2._crc_bit(b)
    assert e.crc == e2.crc


# ------------------------------------------------------------- core rules --
def test_delay_side_set_and_wrap():
    e = make("""
        .side_set 2
        .config side_base 4
            set x, 1 side 1 [2]
        .wrap_target
        a:  set y, 2 side 2
            nop      side 3 [1]
        .wrap
    """)
    pcs, pins = [], []
    for _ in range(9):
        e.tick()
        pcs.append(e.pc)
        pins.append((e.pin_out >> 4) & 3)
    # t1 set (delay 2), t2-3 idle, t4 set y, t5 nop (wraps, delay 1), t6 idle, ...
    assert pcs == [1, 1, 1, 2, 1, 1, 2, 1, 1]
    assert pins == [1, 1, 1, 2, 3, 3, 2, 3, 3]


def test_side_set_applies_on_stall_and_wins():
    e = make("""
        .side_set 1
        .config side_base 0, set_base 0, set_count 2
            set pins, 0b10  side 1
            pull            side 0
    """)
    e.tick()
    assert e.pin_out & 3 == 0b11            # side-set overrides SET on pin 0
    e.tick()
    assert e.stalled and e.pc == 1 and e.pin_out & 1 == 0


def test_jmp_conditions():
    e = make("""
            set x, 2
        l:  jmp x--, l          ; taken twice, falls through with x = 0xffffffff
            jmp !x, bad
            set y, 0
            jmp !y, y0
        bad: jmp bad
        y0: jmp y--, bad        ; y == 0: not taken, y -> 0xffffffff
            jmp x!=y, bad
            set y, 1
            jmp x!=y, ok
            jmp bad
        ok: set cond, x0
            jmp cond, ok2
            jmp bad
        ok2: jmp !osre, bad     ; OSR count 32 >= 32: empty, not taken
        fin: jmp fin
    """)
    e.run(40)
    assert e.pc == 15
    assert e.x == 0xFFFFFFFF and e.y == 1


def test_wait_timeout():
    e = make("""
        .config timer 5, cond_sel timeout
            wait 1 gpio 3
            wait 1 cond
        e:  jmp e
    """)
    stalls = 0
    while e.pc == 0:
        e.tick()
        stalls += e.stalled
    assert stalls == 5 and e.timeout == 1
    e.tick()
    assert e.pc == 2                        # COND timeout true
    e2 = make(".config timer 0\nwait 1 flag 2\nnop")
    e2.run(1000)
    assert e2.pc == 0 and e2.timeout == 0
    e2.shared.set_flag(2)
    e2.tick()
    assert e2.pc == 1 and e2.shared.flag(2) == 1   # WAIT does not clear the flag


def test_wait_sources():
    sh = Shared(gpio_in=0)
    e = make("""
        .config in_base 10
            wait 1 pin 1        ; GPIO 11
            wait 0 gpio 11
            wait 1 flag 5
            nop
    """, shared=sh)
    e.run(3)
    assert e.pc == 0
    sh.gpio_in = 1 << 11
    e.run(3)
    assert e.pc == 1
    sh.gpio_in = 0
    e.run(3)
    assert e.pc == 2
    sh.set_flag(5)
    e.run(1)
    assert e.pc == 3


def test_gpio_12_15_read_zero():
    e = make(".config in_base 12\nin pins, 4\nmov x, pins", gpio_in=0xFFFF)
    e.run(2)
    assert e.isr == 0 and e.isr_count == 4      # GPIO 12..15 read as 0
    assert e.x == 0xFFF0                        # 16 bits from GPIO 12, wrapping to GPIO 0..11


def test_in_shift_directions_and_autopush():
    e = make("""
        .config in_right 0, autopush 1, push_thresh 12
            in x, 4
            in x, 4
            in x, 4         ; count 12 -> autopush
            in y, 32
    """)
    e.x, e.y = 0xABC, 0x12345678
    e.run(3)
    assert e.pop_rx() == 0xCCC and e.isr_count == 0
    e.tick()
    assert e.isr == 0 and e.isr_count == 0 and e.pop_rx() == 0x12345678
    r = make(".config in_right 1\nin x, 4\nin x, 8")
    r.x = 0x1F5
    r.run(2)
    assert r.isr == 0xF5500000 and r.isr_count == 12


def test_autopush_stall_when_rx_full():
    e = make(".config autopush 1, push_thresh 1\nin x, 1")
    e.x = 1
    e.run(FIFO_DEPTH)
    assert len(e.rx) == FIFO_DEPTH and not e.stalled
    e.tick()
    assert e.stalled and e.isr == 0 and e.isr_count == 0
    e.pop_rx()
    e.tick()
    assert not e.stalled and len(e.rx) == FIFO_DEPTH


def test_out_directions_autopull_and_stall():
    e = make("""
        .config out_right 0, autopull 1, pull_thresh 16, out_base 2
            out x, 4
            out y, 12
            out pins, 4
    """)
    e.push_tx(0xABCD1234)
    e.run(2)
    assert e.x == 0xA and e.y == 0xBCD and e.osr_count == 16
    e.tick()                         # count 16 >= 16: autopull, FIFO empty -> stall
    assert e.stalled and e.pc == 2
    e.push_tx(0x50000000)
    e.tick()
    assert (e.pin_out >> 2) & 15 == 5 and e.osr_count == 4
    r = make(".config out_right 1\nmov osr, x\nout y, 8\nout pindirs, 3\nout isr, 5")
    r.x = 0x12345678
    r.run(4)
    assert r.y == 0x78 and r.pin_dir == 0b110 and r.isr == 0x0A and r.isr_count == 5
    assert r.osr == 0x1234 and r.osr_count == 16


def test_out_pc_and_mov_pc():
    e = make("""
        .config out_right 1
            out pc, 5
            nop
            nop
        t:  mov pc, y
            nop
            nop
        e:  jmp e
    """)
    e.y = 6
    e.osr = 3
    e.tick()
    assert e.pc == 3
    e.tick()
    assert e.pc == 6


def test_push_pull_variants():
    e = make("""
            push iffull         ; isr count 0 < 32: nothing
            push noblock
            pull noblock        ; TX empty: OSR = X
            pull ifempty        ; OSR count 0 < 32: nothing
            pull
    """)
    e.x = 0x77
    e.isr, e.isr_count = 5, 3
    e.tick()
    assert e.isr == 5 and not e.rx
    e.tick()
    assert e.pop_rx() == 5 and e.isr == 0
    e.tick()
    assert e.osr == 0x77 and e.osr_count == 0
    e.tick()
    assert e.pc == 4
    e.tick()
    assert e.stalled
    e.push_tx(9)
    e.tick()
    assert e.osr == 9 and e.pc == 0
    f = make("push noblock\npush")
    for _ in range(4):
        f.rx.append(0)
    f.isr, f.isr_count = 1, 1
    f.tick()
    assert len(f.rx) == 4 and f.isr == 0 and f.isr_count == 0   # dropped
    f.tick()
    assert f.stalled


def test_mov_ops_and_status():
    sh = Shared(gpio_in=0b1010_0000)
    e = make("""
        .config in_base 4, out_base 8
            mov x, ~null
            mov y, ::x
            mov isr, ::y
            mov y, pins
            mov pins, y
            mov pindirs, ~null
            mov osr, status
    """, shared=sh)
    e.isr_count = 5
    e.tick()
    assert e.x == 0xFFFFFFFF
    e.x = 1
    e.run(2)
    assert e.y == 0x80000000 and e.isr == 1 and e.isr_count == 0
    e.run(2)
    assert e.y == 0b1010                         # GPIO 5,7 -> bits 1,3 from IN_BASE 4
    assert e.pin_out == 0b1010 << 8
    e.tick()
    assert e.pin_dir == 0xFFFF
    e.push_tx(1)
    e.push_tx(2)
    e.rx.extend([0, 0, 0, 0])
    sh.flags = 0x81
    e.timeout = 1
    e.stuff_run = 5
    e.tick()
    assert e.osr == (0 | 1 << 1 | 2 << 2 | 4 << 5 | 0x81 << 8 | 1 << 16 | 5 << 17)


def test_mov_bitrev():
    e = make("mov x, ::y")
    e.y = 0x00000001
    e.tick()
    assert e.x == 0x80000000 and bitrev32(0x12345678) == 0x1E6A2C48


def test_flags():
    sh = Shared()
    e = make("""
            flag set 6
            flag clear 6
            flag wait 3
            nop
    """, shared=sh)
    e.tick()
    assert sh.flags == 0x40
    e.tick()
    assert sh.flags == 0
    e.run(3)
    assert e.stalled and e.pc == 2
    sh.write_flags(0x08)
    e.tick()
    assert sh.flags == 0 and e.pc == 3


def test_sync():
    sh = Shared(gpio_in=1 << 5)
    e = make("""
        .config in_base 5, crc_init 0x1234, timer 1
            sync phase | line | timeout | crc
    """, shared=sh)
    e.acc, e.stuff_run, e.timeout, e.crc, e.nrzi_last = 77, 3, 1, 9, 0
    e.tick()
    assert (e.acc, e.stuff_run, e.timeout, e.crc, e.nrzi_last) == (0, 0, 0, 0x1234, 1)


def test_set_and_cond_sources():
    sh = Shared(gpio_in=1 << 9)
    e = make("""
        .config set_base 14, set_count 3, jmp_pin 9, cond_sel x0
            set pins, 0b101
            set pindirs, 0b111
            set cond, jmp_pin
    """, shared=sh)
    assert e.cond_sel == 7
    e.run(3)
    assert e.pin_out == (1 << 14) | (1 << 0) and e.pin_dir == (3 << 14) | 1
    assert e.cond() == 1
    for sel, setup, want in [
        (1, lambda: setattr(e, "stuff_run", 0), 0),
        (3, lambda: setattr(e, "timeout", 1), 1),
        (4, lambda: e.push_tx(1), 1),
        (5, lambda: None, 1),
        (6, lambda: setattr(e, "osr", 0x80000000), 1),
        (7, lambda: setattr(e, "x", 2), 0),
    ]:
        e.cond_sel = sel
        setup()
        assert e.cond() == want, sel
    e.regs[4] = 2 | 0 << 4          # STUFF_EN, STUFF_LEN 0: run 0 == 0
    e.cond_sel = 1
    assert e.cond() == 1


def test_restart_state():
    e = make(".config crc_init 0x55, cond_sel 3\n.start s\nnop\ns: nop")
    e.x, e.y = 1, 2
    e.pin_out = e.pin_dir = 0xFF
    e.push_tx(1)
    e.rx.append(2)
    e.timeout, e.stuff_run, e.cond_sel = 1, 4, 0
    e.restart()
    assert (e.pc, e.osr_count, e.isr_count, e.crc, e.cond_sel) == (1, 32, 0, 0x55, 3)
    assert (e.pin_out, e.pin_dir, len(e.tx), len(e.rx), e.timeout, e.stuff_run) == (0,) * 6
    assert (e.x, e.y) == (1, 2)


def test_clock_divider():
    e = make(".config clkdiv 2.5\nset x, 0")
    ticks = [e.clock() for _ in range(10)]
    assert sum(ticks) == 4 and ticks == [False, False, True, False, True] * 2
    d = make("set x, 0")              # CLKDIV 1.0: a tick every clock
    assert all(d.clock() for _ in range(5))
    d.enabled = False
    assert not d.clock() and not d.tick()


def test_pin_fabric():
    sh = Shared()
    e0, e1 = Engine(sh, 0), Engine(sh, 1)
    e0.pin_dir, e0.pin_out = 0b0111, 0b0101
    e1.pin_dir, e1.pin_out = 0b1100, 0b0000
    e1.regs[2] |= 1 << 24             # e1 open drain
    oe, val = pin_fabric([e1, e0])
    # pin0,1 from e0 (push-pull); pins 2,3 from e1 (open drain, out 0 -> drive low)
    assert oe == 0b1111 and val == 0b0001
    e1.pin_out = 0b1000
    oe, val = pin_fabric([e0, e1])
    assert oe == 0b0111 and val == 0b0001
