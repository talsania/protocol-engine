# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""Self-check of pe_tb_lib against the stand-in DUT in selfcheck/tb_selfcheck.v.

Run with:  cd test/selfcheck && make -B

The stand-in implements a subset of the host SPI protocol (program memory,
STATUS, GPIO read, a one-word loopback FIFO, CONTROL, flags) and lets the host
set uio_out / uio_oe / uo_out[7:4] through config register 0 of engine 0
("PINS"), so the Board resolver can be exercised against real DUT drivers.
The protocol models are exercised against Python-side bit-banged masters.
"""

import random

import cocotb

from pe_tb_lib import (
    Board,
    HostSPI,
    I2cTarget,
    PinRecorder,
    SpiSlave,
    UartSink,
    UartSource,
    UsbLsNrziDecoder,
    bytes_to_bits_lsb,
    nrzi_encode,
)


def pins_word(uio_out=0, uio_oe=0, hi=0, loop_hi=False):
    """Value for the stand-in's PINS register (engine 0, config reg 0)."""
    return (uio_out & 0xFF) | ((uio_oe & 0xFF) << 8) | ((hi & 0xF) << 16) | (int(loop_hi) << 20)


async def setup(dut, **kw):
    board = Board(dut, **kw)
    board.start()
    await board.reset(10)
    return board, HostSPI(board)


# ---------------------------------------------------------------------------
# Python-side masters used only by the self-check
# ---------------------------------------------------------------------------


class BitBangSpiMaster:
    """SPI master on external GPIOs, any mode, used to drive SpiSlave."""

    def __init__(self, board, sck, mosi, miso, cs, mode=0, half=3, bits=8, msb_first=True):
        self.b = board
        self.sck, self.mosi, self.miso, self.cs = sck, mosi, miso, cs
        self.cpol, self.cpha = mode >> 1, mode & 1
        self.half, self.bits, self.msb_first = half, bits, msb_first
        board.drive(cs, 1, self)
        board.drive(sck, self.cpol, self)
        board.drive(mosi, 0, self)

    async def frame(self, words):
        b, h = self.b, self.half
        b.drive(self.sck, self.cpol, self)
        b.drive(self.cs, 0, self)
        await b.cycles(h)
        rx_words = []
        for w in words:
            rx = 0
            for i in range(self.bits):
                pos = self.bits - 1 - i if self.msb_first else i
                bit = (w >> pos) & 1
                if self.cpha == 0:
                    b.drive(self.mosi, bit, self)
                    await b.cycles(h)
                    b.drive(self.sck, 1 - self.cpol, self)
                    await b.cycles(1)
                    r = b.level(self.miso)
                    await b.cycles(h - 1)
                    b.drive(self.sck, self.cpol, self)
                else:
                    b.drive(self.sck, 1 - self.cpol, self)
                    b.drive(self.mosi, bit, self)
                    await b.cycles(h)
                    b.drive(self.sck, self.cpol, self)
                    await b.cycles(1)
                    r = b.level(self.miso)
                    await b.cycles(h - 1)
                rx |= r << pos
            rx_words.append(rx)
        await b.cycles(h)
        b.drive(self.cs, 1, self)
        await b.cycles(2 * h)
        return rx_words


class BitBangI2cMaster:
    """Open-drain I2C controller on external GPIOs, honours clock stretching."""

    def __init__(self, board, scl, sda, half=6):
        self.b, self.scl, self.sda, self.h = board, scl, sda, half
        self.stretched_cycles = 0

    def _sda(self, v):
        self.b.drive(self.sda, v, self, open_drain=True)

    def _scl_low(self):
        self.b.drive(self.scl, 0, self, open_drain=True)

    async def _scl_high(self):
        self.b.drive(self.scl, None, self, open_drain=True)
        await self.b.cycles(1)
        c0 = self.b.cycle
        ok = await self.b.wait_level(self.scl, 1, timeout_cycles=10_000)
        assert ok, "SCL stuck low"
        self.stretched_cycles += self.b.cycle - c0

    async def start(self):
        self._sda(None)
        await self.b.cycles(self.h)
        await self._scl_high()
        await self.b.cycles(self.h)
        self._sda(0)
        await self.b.cycles(self.h)
        self._scl_low()
        await self.b.cycles(self.h)

    async def stop(self):
        self._sda(0)
        await self.b.cycles(self.h)
        await self._scl_high()
        await self.b.cycles(self.h)
        self._sda(None)
        await self.b.cycles(self.h)

    async def _clock_bit(self, out_bit):
        self._sda(out_bit)
        await self.b.cycles(self.h)
        await self._scl_high()
        await self.b.cycles(self.h // 2)
        r = self.b.level(self.sda)
        await self.b.cycles(self.h - self.h // 2)
        self._scl_low()
        await self.b.cycles(1)
        return r

    async def write_byte(self, v):
        for i in range(7, -1, -1):
            await self._clock_bit((v >> i) & 1)
        ack = await self._clock_bit(1) == 0
        return ack

    async def read_byte(self, ack):
        v = 0
        for _ in range(8):
            v = (v << 1) | await self._clock_bit(1)
        await self._clock_bit(0 if ack else 1)
        self._sda(None)
        return v

    async def write(self, addr, data):
        await self.start()
        acks = [await self.write_byte(addr << 1)]
        for d in data:
            acks.append(await self.write_byte(d))
        await self.stop()
        return acks

    async def read(self, addr, n):
        await self.start()
        ack = await self.write_byte((addr << 1) | 1)
        out = []
        if ack:
            for i in range(n):
                out.append(await self.read_byte(ack=i < n - 1))
        await self.stop()
        return ack, bytes(out)


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_host_spi_commands(dut):
    """HostSPI framing and every command against the stand-in."""
    board, host = await setup(dut)
    rng = random.Random(1)
    words = [rng.randrange(1 << 16) for _ in range(32)]
    await host.write_prog(0, words)
    assert await host.read_prog_block(0, 32) == words
    assert await host.read_prog(5) == words[5]

    st = await host.read_status()
    assert st["enabled"] == 0 and st["flags"] == 0 and st["rx_not_empty"] == 0
    await host.control(0b1011, 0)
    await host.write_flags(0x5A)
    st = await host.read_status()
    assert st["enabled"] == 0b1011, st
    assert st["flags"] == 0x5A, st
    assert board.host_irq == 1  # flags[7:4] != 0

    await host.write_flags(0)
    assert await host.pop_rx(0) == 0  # empty
    await host.push_tx(0, 0xDEADBEEF)
    assert (await host.read_status())["rx_not_empty"] == 1
    assert board.host_irq == 1
    assert await host.pop_rx(0) == 0xDEADBEEF
    assert await host.pop_rx(0) == 0
    assert board.host_irq == 0

    # an incomplete write frame is discarded
    await host.transfer([0x03, 0x12])
    assert await host.read_prog(3) == words[3]
    # extra bytes after a command are ignored
    await host.transfer([0x04, 0xAB, 0xCD, 0xEE, 0xFF])
    assert await host.read_prog(4) == 0xABCD

    # slower SCK also works
    slow = HostSPI(board, half_period=7)
    await slow.write_prog(31, 0x1357)
    assert await slow.read_prog(31) == 0x1357

    # load() convenience
    await host.load([0x1111, 0x2222], {0: {1: 7}}, base=10, enable_mask=0b0001)
    assert await host.read_prog_block(10, 2) == [0x1111, 0x2222]
    assert (await host.read_status())["enabled"] == 1
    board.assert_no_contention()


@cocotb.test()
async def test_read_gpio_and_shadow(dut):
    """read_gpio sees external drives; GPIO 8..11 drives never disturb host SPI."""
    board, host = await setup(dut)
    board.drive(0, 0)
    board.drive(5, 0)
    board.drive(8, 1)
    board.drive(11, 1)
    await board.cycles(5)
    v = await host.read_gpio()
    # uio pull-ups: undriven 1..4, 6, 7 read 1
    assert v == (0b1101_1110 | (0b1001 << 8)), hex(v)
    assert board.input_level(8) == 1 and board.input_level(9) == 0
    assert board.level(12) == 0 and board.level(15) == 0
    board.drive(13, 1)  # ignored
    assert board.level(13) == 0

    # toggle GPIO 8..11 inputs from another coroutine while SPI runs
    async def toggler():
        for i in range(400):
            board.drive(8 + (i % 4), i & 1)
            await board.cycles(3)

    t = cocotb.start_soon(toggler())
    for a in range(8):
        await host.write_prog(a, 0x0F0F ^ a)
    for a in range(8):
        assert await host.read_prog(a) == 0x0F0F ^ a
    t.cancel()
    board.assert_no_contention()


@cocotb.test()
async def test_board_resolution(dut):
    """DUT drivers, pulls, open-drain wired-AND and contention detection."""
    board, host = await setup(dut)
    # pulls on undriven lines
    await board.cycles(2)
    assert board.level(2) == 1
    board.set_pull(2, "down")
    await board.cycles(2)
    assert board.level(2) == 0
    board.set_pull(2, "float")
    await board.cycles(2)
    assert board.level(2) == 0
    board.set_pull(2, "up")

    # DUT push-pull on uio[1:0]: 1 on pin 0, 0 on pin 1
    await host.write_cfg(0, 0, pins_word(uio_out=0b01, uio_oe=0b11))
    await board.cycles(2)
    assert board.level(0) == 1 and board.level(1) == 0
    assert board.uio_oe == 0b11

    # open-drain style: DUT pulls pin 3 low, external OD also low -> no contention
    await host.write_cfg(0, 0, pins_word(uio_out=0b0000_0000, uio_oe=0b0000_1000))
    board.drive(3, 0, "odx", open_drain=True)
    await board.cycles(3)
    assert board.level(3) == 0
    board.drive(3, 1, "odx", open_drain=True)  # release
    await board.cycles(3)
    assert board.level(3) == 0  # DUT still pulls
    await host.write_cfg(0, 0, pins_word(uio_oe=0))
    await board.cycles(3)
    assert board.level(3) == 1  # pull-up
    board.drive(3, 0, "odx", open_drain=True)
    await board.cycles(2)
    assert board.level(3) == 0
    board.release(3, "odx")
    assert board.contention_errors == 0

    # two external open-drain drivers + pull-up
    board.drive(4, 0, "a", open_drain=True)
    board.drive(4, 1, "b", open_drain=True)
    await board.cycles(2)
    assert board.level(4) == 0 and board.contention_errors == 0
    board.release(4, "a")
    await board.cycles(2)
    assert board.level(4) == 1

    # contention: DUT drives 1 while an external model drives 0
    await host.write_cfg(0, 0, pins_word(uio_out=0x20, uio_oe=0x20))
    await board.cycles(2)
    assert board.level(5) == 1
    board.drive(5, 0, "bad")
    await board.cycles(3)
    assert board.contention_errors == 1, board.contention_log
    assert board.contention_log[0][1] == 5
    assert board.level(5) == 0
    await board.cycles(5)
    assert board.contention_errors == 1  # counted once per onset
    board.release(5, "bad")
    await board.cycles(2)
    # open-drain external pulling low against a push-pull DUT 1 is contention too
    board.drive(5, 0, "od", open_drain=True)
    await board.cycles(2)
    assert board.contention_errors == 2
    board.release(5, "od")
    # push-pull external 1 vs external 0
    board.drive(6, 1, "p")
    board.drive(6, 0, "q")
    await board.cycles(2)
    assert board.contention_errors == 3
    board.release_all("p")
    board.release_all("q")

    # GPIO 8..11 outputs from uo_out[7:4], and the in->out loopback
    await host.write_cfg(0, 0, pins_word(hi=0b1010))
    await board.cycles(2)
    assert [board.level(g) for g in (8, 9, 10, 11)] == [0, 1, 0, 1]
    await host.write_cfg(0, 0, pins_word(loop_hi=True))
    board.drive(8, 1)
    board.drive(9, 0)
    await board.cycles(4)
    assert board.level(8) == 1 and board.level(9) == 0
    assert board.input_level(8) == 1

    # connect(): GPIO 0 driven by DUT copied onto GPIO 1 (external)
    await host.write_cfg(0, 0, pins_word(uio_out=0x01, uio_oe=0x01))
    board.connect(0, 1)
    await board.cycles(3)
    assert board.level(1) == 1
    await host.write_cfg(0, 0, pins_word(uio_out=0x00, uio_oe=0x01))
    await board.cycles(3)
    assert board.level(1) == 0
    board.disconnect_all()
    await board.cycles(2)
    assert board.level(1) == 1  # pull-up again


@cocotb.test()
async def test_uart_models(dut):
    """UartSource -> UartSink, framing errors, and loopback through the DUT."""
    board, host = await setup(dut)
    # direct: both models on uio pin 5 (DUT not driving)
    src = UartSource(board, 5, 1_000_000)
    sink = UartSink(board, 5, 1_000_000)
    msg = bytes(range(0, 256, 17)) + b"\x00\xff\x55"
    await src.send(msg)
    await board.cycles(100)
    assert bytes(sink.data) == msg, sink.data
    assert sink.framing_errors == 0
    await src.send(0xA5, bad_stop=True)
    await src.send(0x3C)
    await board.cycles(200)
    assert sink.framing_errors == 1
    assert sink.errors[0][1] == 0xA5
    assert sink.data[-1] == 0x3C
    src.stop()
    sink.stop()

    # through the DUT: GPIO 9/10 inputs looped to outputs, with SPI traffic in parallel
    await host.write_cfg(0, 0, pins_word(loop_hi=True))
    s9 = UartSource(board, 9, 2_000_000)
    s10 = UartSource(board, 10, 1_500_000, stop_bits=2)
    k9 = UartSink(board, 9, 2_000_000)
    k10 = UartSink(board, 10, 1_500_000)
    s9.send_nowait(b"hello engine")
    s10.send_nowait(b"\x01\x80\x7e")
    for a in range(6):
        await host.write_prog(a, 0xC0DE + a)
        assert await host.read_prog(a) == 0xC0DE + a
    await s9.wait_idle()
    await s10.wait_idle()
    await board.cycles(100)
    assert bytes(k9.data) == b"hello engine"
    assert bytes(k10.data) == b"\x01\x80\x7e"
    assert k9.framing_errors == 0 and k10.framing_errors == 0
    board.assert_no_contention()


@cocotb.test()
async def test_spi_slave_modes(dut):
    """SpiSlave in all four modes against a bit-banged master."""
    board, _host = await setup(dut)
    for mode in range(4):
        slave = SpiSlave(board, sck=4, mosi=5, miso=6, cs=7, mode=mode)
        master = BitBangSpiMaster(board, 4, 5, 6, 7, mode=mode)
        slave.queue_response([0xA5, 0x3C, 0x81])
        rx = await master.frame([0x12, 0x34, 0xF0])
        assert slave.frames[-1] == [0x12, 0x34, 0xF0], (mode, slave.frames)
        assert rx == [0xA5, 0x3C, 0x81], (mode, [hex(x) for x in rx])
        # next frame: queue empty -> fill
        rx = await master.frame([0x00])
        assert rx == [0xFF], (mode, rx)
        # a response that was never clocked is kept for the next frame
        slave.queue_response([0x5A])
        await master.frame([])
        rx = await master.frame([0x99])
        assert rx == [0x5A], (mode, rx)
        assert slave.frames[-1] == [0x99]
        slave.stop()
        board.release_all(master)
        await board.cycles(5)

    # 16-bit LSB-first words
    slave = SpiSlave(board, sck=4, mosi=5, miso=6, cs=7, mode=1, bits=16, msb_first=False)
    master = BitBangSpiMaster(board, 4, 5, 6, 7, mode=1, bits=16, msb_first=False)
    slave.queue_response([0xBEEF, 0x0102])
    rx = await master.frame([0x1234, 0x8001])
    assert slave.frames[-1] == [0x1234, 0x8001]
    assert rx == [0xBEEF, 0x0102]
    frame = await slave.wait_frame(timeout_ns=10)
    assert frame == [0x1234, 0x8001] or frame == slave.frames[0]
    board.assert_no_contention()


@cocotb.test()
async def test_i2c_target(dut):
    """I2cTarget: write, read, wrong address NACK, clock stretching."""
    board, _host = await setup(dut)
    tgt = I2cTarget(board, scl=2, sda=3, addr7=0x42)
    m = BitBangI2cMaster(board, scl=2, sda=3)
    acks = await m.write(0x42, [0x10, 0x55, 0xAA])
    assert acks == [True, True, True, True], acks
    assert tgt.writes == [b"\x10\x55\xaa"]

    tgt.queue_read([0xDE, 0xAD, 0x01])
    ack, data = await m.read(0x42, 3)
    assert ack and data == b"\xde\xad\x01", data
    assert tgt.transactions[-1]["read"]

    acks = await m.write(0x17, [0x01])
    assert acks[0] is False
    assert len(tgt.transactions) == 2
    assert tgt.starts == 3 and tgt.stops == 3
    assert m.stretched_cycles == 0
    tgt.stop()

    # clock stretching
    tgt = I2cTarget(board, scl=2, sda=3, addr7=0x42, stretch_cycles=25)
    m = BitBangI2cMaster(board, scl=2, sda=3)
    rec = PinRecorder(board, [2])
    acks = await m.write(0x42, [0x99])
    assert acks == [True, True]
    assert tgt.writes == [b"\x99"]
    assert m.stretched_cycles >= 2 * 10, m.stretched_cycles
    lows = rec.pulse_widths(2, level=0, cycles=True)
    assert max(lows) >= 25, lows
    tgt.queue_read([0x42])
    ack, data = await m.read(0x42, 1)
    assert ack and data == b"\x42"
    board.assert_no_contention()


@cocotb.test()
async def test_pin_recorder(dut):
    """PinRecorder pulse widths and periods, on external and DUT-driven pins."""
    board, host = await setup(dut)
    rec = PinRecorder(board, [1, 8])
    board.drive(1, 0)
    await board.cycles(4)
    for w in (5, 10, 3):
        board.drive(1, 1)
        await board.cycles(w)
        board.drive(1, 0)
        await board.cycles(7)
    assert rec.pulse_widths(1, 1, cycles=True) == [5, 10, 3]
    assert rec.pulse_widths(1, 0, cycles=True) == [4, 7, 7]
    assert rec.periods(1, cycles=True) == [12, 17]
    t_rise = rec.edges(1)[0]
    assert rec.level_at(1, t_rise + 1) == 1
    assert rec.level_at(1, t_rise - 1) == 0

    # DUT-driven GPIO 8 output
    await host.write_cfg(0, 0, pins_word(hi=1))
    await host.write_cfg(0, 0, pins_word(hi=0))
    w = rec.pulse_widths(8, 1)
    assert len(w) == 1 and w[0] > 0
    rec.stop()
    board.assert_no_contention()


async def drive_cells(board, gpio, levels, bit_cycles, owner="enc", dm=None):
    """Drive one level per bit cell (fractional cells allowed, no drift)."""
    c0 = board.cycle
    for k, lv in enumerate(levels):
        board.drive(gpio, lv, owner)
        if dm is not None:
            board.drive(dm, 1 - lv, owner)
        target = c0 + round((k + 1) * bit_cycles)
        await board.cycles(target - board.cycle)


@cocotb.test()
async def test_nrzi_decoder(dut):
    """UsbLsNrziDecoder: single pin with stuffing, and USB LS D+/D- with EOP."""
    board, _host = await setup(dut)
    # single pin, idle high, 8.5 clocks per bit
    board.drive(0, 1, "enc")
    await board.cycles(5)
    dec = UsbLsNrziDecoder(board, dp=0, bit_cycles=8.5, idle_level=1)
    payload = bytes([0xFF, 0xFF, 0x12, 0x7E])  # last bit sent is 0
    bits = bytes_to_bits_lsb(b"\x80" + payload)  # SYNC = 0x80 LSB first
    cells = nrzi_encode(bits, stuff_len=6, initial=1)
    assert len(cells) > len(bits)  # stuffing happened
    await drive_cells(board, 0, cells, 8.5)
    await board.cycles(20 * 9)
    pkt = await dec.wait_packet(timeout_ns=10)
    assert pkt.sync, pkt.bits
    assert pkt.stuff_errors == 0
    assert pkt.payload == payload, pkt.payload.hex()
    dec.stop()
    board.release(0, "enc")

    # USB LS: J = D+ low / D- high; bit time 666.7 ns (40 clocks at 60 MHz)
    board.drive(1, 0, "usb")
    board.drive(2, 1, "usb")
    await board.cycles(5)
    dec = UsbLsNrziDecoder(board, dp=1, dm=2, idle_level=0)
    assert abs(dec.bit_cycles - 40) < 0.01
    payload = bytes([0xC3, 0xFF, 0xFF])  # ends with ones: kept thanks to SE0 EOP
    cells = nrzi_encode(bytes_to_bits_lsb(b"\x80" + payload), stuff_len=6, initial=0)
    await drive_cells(board, 1, cells, 40, owner="usb", dm=2)
    # EOP: SE0 for 2 bits, then J
    board.drive(1, 0, "usb")
    board.drive(2, 0, "usb")
    await board.cycles(80)
    board.drive(2, 1, "usb")
    await board.cycles(40)
    pkt = await dec.wait_packet(timeout_ns=10)
    assert pkt.eop and pkt.sync and pkt.stuff_errors == 0
    assert pkt.payload == payload, pkt.payload.hex()
    board.assert_no_contention()


@cocotb.test(expect_error=AssertionError)
async def test_strict_contention_fails_test(dut):
    """With Board(strict=True) a contention fails the running test."""
    board = Board(dut, strict=True)
    board.start()
    await board.reset(4)
    board.drive(6, 1, "p")
    board.drive(6, 0, "q")
    await board.cycles(5)
