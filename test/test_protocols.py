# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""End-to-end protocol tests: assembled programs from sw/programs running on the
RTL, checked against the protocol models in pe_tb_lib.

Run with: make -B COCOTB_TEST_MODULES=test_protocols
"""

import os
import sys

import cocotb

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "sw"))

import peasm  # noqa: E402
from pe_tb_lib import (Board, HostSPI, I2cTarget, PinRecorder, SpiSlave,  # noqa: E402
                       UartSink, UartSource, UsbLsNrziDecoder)

CLK_NS = 16.0                 # cocotb needs an even ps period; 62.5 MHz
SIM_HZ = 1e9 / CLK_NS
PROG_DIR = os.path.join(HERE, "..", "sw", "programs")


def asm(name, replace=None):
    """Assemble sw/programs/<name>.pe, optionally rewriting .config lines."""
    with open(os.path.join(PROG_DIR, name + ".pe")) as f:
        src = f.read()
    for old, new in (replace or {}).items():
        assert old in src, old
        src = src.replace(old, new)
    return peasm.assemble(src, filename=name + ".pe")


def baud_at_sim_clock(nominal):
    """Programs set CLKDIV for 60 MHz; the simulation clock is 62.5 MHz."""
    return nominal * SIM_HZ / 60e6


async def bring_up(dut, **pulls):
    board = Board(dut, clk_period_ns=CLK_NS, pulls=pulls or None)
    board.start()
    await board.reset(10)
    return board, HostSPI(board)


async def load(host, engine, prog, base):
    p = prog.relocate(base)
    await host.write_prog(base, p.words)
    for reg, val in p.config.items():
        await host.write_cfg(engine, reg, val)
    return p


@cocotb.test()
async def test_four_engines_at_once(dut):
    """UART TX (E0), UART RX (E1), SPI master (E2) and NRZI line coder (E3)
    share program memory (26 of 32 words) and run at the same time. The host
    keeps the 2-word FIFOs fed and drained while they run."""
    board, host = await bring_up(dut)
    await host.control(0, 0)

    uart_tx = asm("uart_tx")
    uart_rx = asm("uart_rx", {".config in_base 0": ".config in_base 1"})
    spi = asm("spi_master_mode0", {
        ".config side_base 0, out_base 1, in_base 2, set_base 0, set_count 4":
        ".config side_base 4, out_base 5, in_base 6, set_base 4, set_count 4"})
    usb = asm("usb_ls_tx_nrzi", {".config out_base 0, set_base 0, set_count 1":
                                 ".config out_base 8, set_base 8, set_count 1"})

    await load(host, 0, uart_tx, 0)
    await load(host, 1, uart_rx, 8)
    await load(host, 2, spi, 14)
    await load(host, 3, usb, 23)
    assert await host.read_prog_block(0, 26) == (
        uart_tx.words + uart_rx.relocate(8).words + spi.relocate(14).words
        + usb.relocate(23).words)

    baud = baud_at_sim_clock(115200)
    sink = UartSink(board, 0, baud)
    source = UartSource(board, 1, baud)
    slave = SpiSlave(board, sck=4, mosi=5, miso=6, cs=7, mode=0)

    tx_bytes = b"PDEU\x00\xff\x5a"
    spi_out = [0xA5, 0x3C, 0x81]
    spi_in = [0x5A, 0xC3, 0x7E]
    usb_bytes = bytes([0x80, 0xFF, 0x2D])        # SYNC, then a run of 1s that needs stuffing
    rx_bytes = b"\x42\xa7\x00\xff"
    await host.control(0, 0xF)                   # restart all four (this empties the FIFOs)
    for b in tx_bytes[:2]:
        await host.push_tx(0, b)                 # the FIFOs are 2 words deep
    for b in spi_out[:2]:
        await host.push_tx(2, b << 24)
    for r in spi_in:
        slave.queue_response(r)

    # GPIO 8 is an output-only pin (uo_out[4]), so it reads 0 until E3 drives
    # the idle level. Start E3 alone first; it drives the line high and waits
    # on its empty FIFO. Then start the others and feed E3 with a faster host
    # clock so its FIFO never runs dry: one byte on the line is 320 clocks and
    # one push is 160, so three back-to-back pushes never overfill 2 words.
    await host.control(0x8)
    await board.cycles(100)
    usb_dec = UsbLsNrziDecoder(board, dp=8, bit_cycles=40, stuff_len=6,
                               idle_level=1, packet_bits=24)
    await host.control(0xF)
    fast = HostSPI(board, half_period=2)
    for b in usb_bytes:
        await fast.push_tx(3, b)
    source.send_nowait(rx_bytes)

    # One host loop keeps the UART TX and SPI TX FIFOs fed and drains the
    # UART RX and SPI RX FIFOs, since none of them holds more than 2 words.
    tx_pending, spi_pending = list(tx_bytes[2:]), list(spi_out[2:])
    received, spi_rx = [], []
    for _ in range(4000):
        if not (tx_pending or spi_pending or len(received) < len(rx_bytes)
                or len(spi_rx) < len(spi_in)):
            break
        st = await host.read_status()
        if tx_pending and not st["tx_full"] & 1:
            await host.push_tx(0, tx_pending.pop(0))
        if spi_pending and not st["tx_full"] & 4:
            await host.push_tx(2, spi_pending.pop(0) << 24)
        if st["rx_not_empty"] & 2:
            received.append((await host.pop_rx(1)) & 0xFF)
        if st["rx_not_empty"] & 4:
            spi_rx.append((await host.pop_rx(2)) & 0xFF)
        await board.cycles(200)

    got = await sink.recv(len(tx_bytes), timeout_ns=3e6)
    assert got == tx_bytes, got

    pkt = await usb_dec.wait_packet(timeout_ns=1e6)
    assert pkt.stuff_errors == 0
    assert pkt.bytes == usb_bytes, pkt.bytes.hex()

    assert [slave.frame_bytes(i)[0] for i in range(3)] == spi_out
    assert spi_rx == spi_in, spi_rx
    assert bytes(received) == rx_bytes, received

    board.assert_no_contention()


@cocotb.test()
async def test_i2c_write(dut):
    """I2C master (open drain, one byte per transaction): the target ACKs its own
    address and the wrong address gets a NACK."""
    board, host = await bring_up(dut)
    target = I2cTarget(board, scl=1, sda=0, addr7=0x50)
    prog = asm("i2c_master")
    await host.control(0, 0)
    await load(host, 0, prog, 0)
    await host.control(0, 0x1)                   # restart first: it empties the FIFOs
    addrs = [0x50 << 1, 0x22 << 1, 0x50 << 1]   # right, wrong, right address
    for byte in addrs[:2]:                       # the TX FIFO is 2 words deep
        await host.push_tx(0, byte << 24)
    await host.control(0x1)
    await host.push_tx_wait(0, addrs[2] << 24)
    acks = []
    for _ in range(3):                           # about 100 us per transaction at 100 kHz
        for _ in range(400):
            if (await host.read_status())["rx_not_empty"] & 1:
                break
            await board.cycles(500)
        acks.append((await host.pop_rx(0)) & 1)
    assert acks == [0, 1, 0], acks               # 0 = ACK, 1 = NACK
    assert len(target.writes) == 2, target.transactions
    board.assert_no_contention()


@cocotb.test()
async def test_toggle_period(dut):
    """SET 1 / SET 0 / JMP at CLKDIV 1: one instruction per clock gives a
    3-clock period, high for 1 clock."""
    board, host = await bring_up(dut)
    prog = peasm.assemble(
        ".config set_base 0, set_count 1\n"
        "  set pindirs, 1\n"
        ".wrap_target\n"
        "top:\n"
        "  set pins, 1\n"
        "  set pins, 0\n"
        "  jmp top\n"
        ".wrap\n")
    await host.control(0, 0)
    await load(host, 0, prog, 0)
    rec = PinRecorder(board, [0])
    await host.control(1, 1)
    await board.cycles(200)
    periods = rec.periods(0, rising=True, cycles=True)[2:]
    highs = rec.pulse_widths(0, level=1, cycles=True)[2:]
    assert periods and set(periods) == {3}, periods
    assert set(highs) == {1}, highs
