# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""Host frame builders/decoders and the Host class, against a fake chip that
implements docs/isa.md section 3 on top of the reference model."""
import os

import pytest

import pe_host
import peasm
from pe_host import Host, decode_status
from pemodel import Engine, Shared

SW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_frames():
    assert pe_host.write_prog(5, 0xBEEF) == [0x05, 0xBE, 0xEF]
    assert pe_host.read_prog(31) == [0x3F, 0, 0]
    assert pe_host.write_cfg(2, 3, 0x01020304) == [0x40 + 0x20 + 3, 1, 2, 3, 4]
    assert pe_host.write_cfg(3, 15, 0xFFFFFFFF) == [0x7F, 255, 255, 255, 255]
    assert pe_host.push_tx(1, 0xA5) == [0x81, 0, 0, 0, 0xA5]
    assert pe_host.pop_rx(3) == [0xC3, 0, 0, 0, 0]
    assert pe_host.read_status() == [0xE0, 0, 0, 0, 0]
    assert pe_host.read_gpio() == [0xE1, 0, 0]
    assert pe_host.control(0b0101, 0b0001) == [0xF0, 0x15]
    assert pe_host.write_flags(0x81) == [0xF1, 0x81]
    for bad in (lambda: pe_host.write_prog(32, 0), lambda: pe_host.write_cfg(4, 0, 0),
                lambda: pe_host.write_cfg(0, 16, 0), lambda: pe_host.control(16),
                lambda: pe_host.write_prog(0, 0x10000)):
        with pytest.raises(ValueError):
            bad()


def test_decoders():
    assert pe_host.decode_word([0, 0x12, 0x34, 0x56, 0x78]) == 0x12345678
    assert pe_host.decode_prog(b"\x00\xbe\xef") == 0xBEEF
    w = pe_host.encode_status(enabled=0b0011, rx_not_empty=0b0100, tx_full=0b1000,
                              stalled=0b0001, flags=0xA5, timeout=0b0010)
    assert w == 0x3 | 0x4 << 4 | 0x8 << 8 | 0x1 << 12 | 0xA5 << 16 | 0x2 << 24
    d = decode_status([0] + [(w >> s) & 255 for s in (24, 16, 8, 0)])
    assert d["enabled"] == 3 and d["rx_not_empty"] == 4 and d["tx_full"] == 8
    assert d["stalled"] == 1 and d["flags"] == 0xA5 and d["timeout"] == 2
    assert d["engines"][1] == {"enabled": 1, "rx_not_empty": 0, "tx_full": 0,
                               "stalled": 0, "timeout": 1}


class FakeChip:
    """Byte-level SPI target per section 3 (frame = one transfer call)."""

    def __init__(self):
        self.shared = Shared()
        self.eng = [Engine(self.shared, i) for i in range(4)]
        self.frames = []

    def transfer(self, out):
        out = bytes(out)
        self.frames.append(out)
        cmd, data = out[0], out[1:]
        resp = [0] * len(out)

        def val(n):
            if len(data) < n:
                return None      # incomplete write: discarded
            v = 0
            for b in data[:n]:
                v = v << 8 | b
            return v

        def reply(v, n):
            for i in range(n):
                if 1 + i < len(resp):
                    resp[1 + i] = (v >> (8 * (n - 1 - i))) & 255

        if cmd < 0x20:
            v = val(2)
            if v is not None:
                self.shared.mem[cmd] = v
        elif cmd < 0x40:
            reply(self.shared.mem[cmd - 0x20], 2)
        elif cmd < 0x80:
            v = val(4)
            if v is not None:
                self.eng[(cmd >> 4) & 3].write_cfg(cmd & 15, v)
        elif cmd < 0x84:
            v = val(4)
            if v is not None:
                self.eng[cmd & 3].push_tx(v)
        elif 0xC0 <= cmd < 0xC4:
            reply(self.eng[cmd & 3].pop_rx(), 4)
        elif cmd == 0xE0:
            reply(pe_host.encode_status(
                enabled=sum(e.enabled << i for i, e in enumerate(self.eng)),
                rx_not_empty=sum(bool(e.rx) << i for i, e in enumerate(self.eng)),
                tx_full=sum((len(e.tx) == 4) << i for i, e in enumerate(self.eng)),
                stalled=sum((e.enabled and e.stalled) << i for i, e in enumerate(self.eng)),
                flags=self.shared.flags,
                timeout=sum(e.timeout << i for i, e in enumerate(self.eng))), 4)
        elif cmd == 0xE1:
            reply(self.shared.gpio(), 2)
        elif cmd == 0xF0 and data:
            for i, e in enumerate(self.eng):
                if data[0] >> (4 + i) & 1:
                    e.restart()
                e.enabled = bool(data[0] >> i & 1)
        elif cmd == 0xF1 and data:
            self.shared.write_flags(data[0])
        return bytes(resp)


def test_host_load_and_run_uart_tx():
    chip = FakeChip()
    host = Host(chip.transfer)
    prog = peasm.assemble_file(os.path.join(SW, "programs", "uart_tx.pe"))
    host.load_program(1, prog)
    assert [host.read_prog(a) for a in range(len(prog.words))] == prog.words
    e = chip.eng[1]
    for r, v in prog.config.items():
        assert e.regs[r] == v
    host.start(0b0010)
    assert e.enabled and e.pc == prog.start and host.enable_mask == 0b0010
    host.push(1, 0x41)
    st = host.status()
    assert st["enabled"] == 0b0010 and st["tx_full"] == 0
    levels = e.run(100, lambda e: e.pin_out & 1)
    assert levels[3:11] == [0] * 8 and levels[11:19] == [1] * 8      # start, bit0 = 1
    host.write_flags(0x90)
    assert host.status()["flags"] == 0x90
    host.stop(0b0010)
    assert not e.enabled


def test_host_relocate_x_y_and_pop():
    chip = FakeChip()
    host = Host(chip.transfer)
    src = """
        .config x 5, y 0x100, autopush 1, push_thresh 32
        l:  in x, 32
            jmp y--, l
    """
    prog = host.load_program(2, peasm.assemble(src), base=20)
    assert prog.origin == 20 and chip.shared.mem[21] == 0x0094
    e = chip.eng[2]
    assert e.x == 5 and e.y == 0x100 and e.start_addr == 20 and e.wrap_top == 21
    host.start(0b0100)
    e.run(4)
    assert host.status()["rx_not_empty"] == 0b0100
    assert host.pop(2) == 5 and host.pop(2) == 5 and host.pop(2) == 0
    # dict (JSON) form and source text are accepted too
    host.load_program(0, peasm.assemble("nop").to_dict())
    host.load_program(0, "set x, 1")
    assert chip.shared.mem[0] == 0xE021


def test_host_disables_running_engine_before_load():
    chip = FakeChip()
    host = Host(chip.transfer)
    host.start(0b0011)
    chip.frames.clear()
    host.load_program(0, peasm.assemble("nop"))
    assert chip.frames[0] == bytes([0xF0, 0b0010])
    assert host.enable_mask == 0b0010


def test_transfer_length_checked():
    host = Host(lambda b: b"\x00")
    with pytest.raises(IOError):
        host.status()
