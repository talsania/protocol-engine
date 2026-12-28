# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""Assembler / disassembler tests. Expected words are hand-computed from
docs/isa.md section 6: word = op[15:13] | ds[12:8] | operand[7:0]."""
import json
import os
import random
import subprocess
import sys

import pytest

import peasm
from peasm import AsmError, assemble, disasm, encode

SW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROGRAMS = os.path.join(SW, "programs")

# (source, side_count, expected word)
CASES = [
    # JMP 000, operand = cond[7:5] addr[4:0]
    ("jmp 3", 0, 0x0003),
    ("jmp !x, 3", 0, 0x0023),
    ("jmp x--, 5", 0, 0x0045),
    ("jmp !y, 1", 0, 0x0061),
    ("jmp y--, 31", 0, 0x009F),
    ("jmp x!=y, 0", 0, 0x00A0),
    ("jmp x != y, 0", 0, 0x00A0),
    ("jmp cond, 7", 0, 0x00C7),
    ("jmp !osre, 2", 0, 0x00E2),
    # WAIT 001, operand = pol[7] src[6:5] idx[4:0]
    ("wait 1 gpio 5", 0, 0x2085),
    ("wait 0 pin 3", 0, 0x2023),
    ("wait 1 flag 7", 0, 0x20C7),
    ("wait 0 cond", 0, 0x2060),
    ("wait 1 cond", 0, 0x20E0),
    ("wait 1, gpio, 15", 0, 0x208F),
    # IN 010, operand = src[7:5] count[4:0], 32 -> 0
    ("in pins, 1", 0, 0x4001),
    ("in x, 32", 0, 0x4020),
    ("in y, 8", 0, 0x4048),
    ("in null, 24", 0, 0x4078),
    ("in dec", 0, 0x4081),
    ("in isr, 4", 0, 0x40A4),
    ("in osr, 16", 0, 0x40D0),
    ("in crc, 5", 0, 0x40E5),
    # OUT 011, operand = dst[7:5] count[4:0]
    ("out pins, 1", 0, 0x6001),
    ("out x, 32", 0, 0x6020),
    ("out y, 3", 0, 0x6043),
    ("out null, 8", 0, 0x6068),
    ("out pindirs, 2", 0, 0x6082),
    ("out pc, 5", 0, 0x60A5),
    ("out isr, 7", 0, 0x60C7),
    ("out enc", 0, 0x60E1),
    # PUSH/PULL 100, operand = pull[7] if[6] block[5] crcclr[4] 0000
    ("push", 0, 0x8020),
    ("push block", 0, 0x8020),
    ("push noblock", 0, 0x8000),
    ("push iffull noblock", 0, 0x8040),
    ("push crcclr", 0, 0x8030),
    ("push iffull block crcclr", 0, 0x8070),
    ("pull", 0, 0x80A0),
    ("pull noblock", 0, 0x8080),
    ("pull ifempty", 0, 0x80E0),
    ("pull ifempty noblock crcclr", 0, 0x80D0),
    # MOV 101, operand = dst[7:5] op[4:3] src[2:0]
    ("mov x, y", 0, 0xA022),
    ("nop", 0, 0xA042),
    ("mov y, y", 0, 0xA042),
    ("mov pins, ~x", 0, 0xA009),
    ("mov pins, !x", 0, 0xA009),
    ("mov isr, ::osr", 0, 0xA075),
    ("mov pc, !status", 0, 0xA0AF),
    ("mov crc, null", 0, 0xA0C3),
    ("mov pindirs, crc", 0, 0xA0E6),
    ("mov osr, isr", 0, 0xA084),
    ("mov x, pins", 0, 0xA020),
    # FLAG/SYNC 110
    ("flag set 3", 0, 0xC003),
    ("flag clear 7", 0, 0xC027),
    ("flag wait 0", 0, 0xC040),
    ("sync phase", 0, 0xC081),
    ("sync line | crc", 0, 0xC08A),
    ("sync timeout", 0, 0xC084),
    ("sync phase line timeout crc", 0, 0xC08F),
    # SET 111, operand = dst[7:5] data[4:0]
    ("set pins, 1", 0, 0xE001),
    ("set x, 31", 0, 0xE03F),
    ("set y, 7", 0, 0xE047),
    ("set pindirs, 3", 0, 0xE083),
    ("set cond, 4", 0, 0xE0A4),
    ("set cond, tx_not_empty", 0, 0xE0A4),
    ("set cond, x0", 0, 0xE0A7),
    # delay / side-set: side = ds[4:5-s], delay = ds[4-s:0]
    ("nop [31]", 0, 0xBF42),
    ("set pins, 0 side 1 [7]", 1, 0xF700),
    ("set pins, 0 [7] side 1", 1, 0xF700),
    ("out pins, 1 side 0 [15]", 1, 0x6F01),
    ("jmp 0 side 5 [3]", 3, 0x1700),
    ("nop side 2 [7]", 2, 0xB742),
    ("nop side 7", 3, 0xBC42),
    ("in pins, 1 side 3", 2, 0x5801),
    (".word 0xBEEF", 0, 0xBEEF),
    ("set x, 0x1f", 0, 0xE03F),
    ("set x, 0b101", 0, 0xE025),
    ("set x, 1 << 4 | 1", 0, 0xE031),
]


@pytest.mark.parametrize("src,s,word", CASES)
def test_encode(src, s, word):
    assert encode(src, s) == word


@pytest.mark.parametrize("src,s,word", CASES)
def test_disasm_round_trip_cases(src, s, word):
    assert encode(disasm(word, s), s) == word


def test_assemble_labels_defines_wrap():
    p = assemble("""
        .program demo
        .side_set 1
        .define N 5
        .config out_base 3, autopull 1, pull_thresh 32, push_thresh 8
        .config clkdiv 52.08
        .start entry
        top:    set x, N        side 0      ; comment
        .wrap_target
        entry:  out pins, 1     side 1 [2]  // another comment
                jmp x--, entry  side 0
        .wrap
        tail:   jmp top         side 1
    """)
    assert p.name == "demo"
    assert p.words == [0xE025, 0x7201, 0x0041, 0x1000]
    assert p.labels == {"top": 0, "entry": 1, "tail": 3}
    assert (p.start, p.wrap_bottom, p.wrap_top, p.side_count) == (1, 1, 2, 1)
    cfg = p.config
    assert cfg[peasm.REG_CLKDIV] == round(52.08 * 256) == 0x3414
    assert cfg[peasm.REG_PINCTRL] == 3 | (1 << 16)
    assert cfg[peasm.REG_EXECCTRL] == 1 | (2 << 8) | (1 << 16)
    assert cfg[peasm.REG_SHIFTCTRL] == (1 << 3) | (8 << 8) | (0 << 16)
    assert peasm.REG_X not in cfg and peasm.REG_Y not in cfg


def test_config_every_field():
    p = assemble("""
        .side_set 2
        .config clkdiv 1.5, out_base 1, set_base 2, set_count 5, side_base 4
        .config in_base 6, jmp_pin 7, open_drain 1, cond_sel crc_ok
        .config in_right 1, out_right 1, autopush 1, autopull 1, push_thresh 31, pull_thresh 32
        .config nrzi 1, stuff_en 1, stuff_len 6
        .config crc_poly 0x8005, crc_init 0xFFFF, crc_check 0x800D, crc_width 16
        .config crc_src out, crc_enable 1, timer 1000, x -1, y 0x1234
        nop side 0
    """)
    c = p.config
    assert c[0] == 0x180
    assert c[1] == 1 | 2 << 4 | 5 << 8 | 4 << 12 | 2 << 16 | 6 << 20 | 7 << 24
    assert c[2] == 0 | 0 << 8 | 0 << 16 | 1 << 24 | 2 << 25
    assert c[3] == 1 | 2 | 4 | 8 | 31 << 8 | 0 << 16
    assert c[4] == 1 | 2 | 6 << 4
    assert (c[5], c[6], c[7]) == (0x8005, 0xFFFF, 0x800D)
    assert c[8] == 15 | 1 << 8 | 1 << 9
    assert c[9] == 1000
    assert c[10] == 0xFFFFFFFF and c[11] == 0x1234


def test_origin_and_relocate():
    p = assemble(".origin 20\nl: jmp l\njmp 21")
    assert p.words == [0x0014, 0x0015] and p.start == 20 and p.wrap_top == 21
    with pytest.raises(AsmError):
        p.relocate(0)
    q = assemble("a: nop\n.wrap_target\nb: jmp a\n.wrap")
    r = q.relocate(10)
    assert r.words == [0xA042, 0x000A] and r.wrap_bottom == 11 and r.wrap_top == 11
    assert r.config[2] == 11 | 11 << 8 | 10 << 16
    with pytest.raises(AsmError):
        q.relocate(31)


@pytest.mark.parametrize("src,msg", [
    ("nop [32]", "delay 32 out of range 0..31"),
    (".side_set 2\nnop side 0 [8]", "delay 8 out of range 0..7"),
    (".side_set 2\nnop side 4", "side value 4 out of range 0..3"),
    (".side_set 1\nnop", "side-set value required"),
    ("nop side 1", "'side' used but .side_set is 0"),
    ("in pins, 0", "bit count 0 out of range 1..32"),
    ("out x, 33", "bit count 33 out of range 1..32"),
    ("in pins", "needs a bit count"),
    ("in dec, 2", "always shifts 1 bit"),
    ("set x, 32", "set value 32 out of range 0..31"),
    ("set cond, 8", "COND_SEL value 8 out of range 0..7"),
    ("set isr, 1", "unknown set destination"),
    ("jmp nowhere", "undefined symbol 'nowhere'"),
    ("jmp 32", "jump target 32 out of range"),
    ("jmp x++, 0", "unknown jmp condition"),
    ("frob x", "unknown instruction 'frob'"),
    ("flag set 8", "flag index 8 out of range 0..7"),
    ("flag toggle 1", "unknown flag action"),
    ("wait 2 gpio 1", "wait polarity 2 out of range"),
    ("wait 1 pin 16", "pin index 16 out of range 0..15"),
    ("wait 1 cond 3", "takes no index"),
    ("push ifempty", "unknown push option"),
    ("pull block noblock", "both 'block' and 'noblock'"),
    ("mov x, ^y", "unknown mov source"),
    ("mov status, x", "unknown mov destination"),
    ("sync", "at least one of"),
    ("sync phase phase", "given twice"),
    ("a: nop\na: nop", "duplicate symbol 'a'"),
    (".side_set 4", "out of range 0..3"),
    (".config bogus 1", "unknown config field"),
    (".config set_count 6", "set_count 6 out of range 0..5"),
    (".config push_thresh 0", "push_thresh 0 out of range 1..32"),
    (".config clkdiv 0.5", "clkdiv 0.5 out of range"),
    (".frob", "unknown directive"),
    (".wrap", ".wrap must follow an instruction"),
    ("nop\n.origin 3", ".origin must come before"),
    ("\n".join(["nop"] * 33), "does not fit 32-word"),
    (".origin 30\nnop\nnop\nnop", "does not fit"),
])
def test_errors(src, msg):
    with pytest.raises(AsmError) as ei:
        assemble(src, filename="t.pe")
    assert msg in str(ei.value)
    assert str(ei.value).startswith("t.pe:")


def test_error_line_number():
    with pytest.raises(AsmError) as ei:
        assemble("; header\n.program p\n  nop\n\n  set x, 99 ; bad\n", filename="p.pe")
    assert ei.value.line == 5
    assert str(ei.value).startswith("p.pe:5: error: set value 99")


def test_disasm_all_words_round_trip():
    """Every 16-bit word round-trips through disasm/encode for all side counts
    (non-canonical words come out as .word)."""
    rng = random.Random(1)
    for s in range(4):
        words = list(range(0, 0x10000, 7)) + [rng.randrange(0x10000) for _ in range(2000)]
        for w in words:
            assert encode(disasm(w, s), s) == w, (hex(w), s, disasm(w, s))


def test_disasm_canonical_forms():
    """All canonical (op, operand) with ds = 0 disassemble to real mnemonics."""
    n_word = 0
    for op in range(8):
        for x in range(256):
            w = (op << 13) | x
            t = disasm(w)
            if t.startswith(".word"):
                n_word += 1
            assert encode(t) == w
    # Non-canonical encodings: WAIT idx high bits, per polarity gpio 16 + pin 16 +
    # flag 24 + cond 31; IN dec / OUT enc with count != 1: 31 each; PUSH/PULL
    # low nibble != 0: 240; MOV op 3: 64; FLAG action 3: 32, idx > 7: 3 * 24;
    # SYNC bits 6:4 != 0: 112, no bits: 1; SET dst 3/6/7: 96, cond data > 7: 24.
    assert n_word == 2 * (16 + 16 + 24 + 31) + 31 + 31 + 240 + 64 + 32 + 72 + 112 + 1 + 96 + 24
    assert disasm(0x1745, 2) == "jmp x--, 5 side 2 [7]"
    assert disasm(0xA042) == "nop"
    assert disasm(0xC08A) == "sync line | crc"


@pytest.mark.parametrize("name,size", [("uart_tx", 8), ("uart_rx", 6), ("spi_master_mode0", 9),
                                       ("i2c_master", 13), ("usb_ls_tx_nrzi", 3)])
def test_example_programs_assemble(name, size):
    p = peasm.assemble_file(os.path.join(PROGRAMS, name + ".pe"))
    assert p.name == name
    assert len(p.words) == size <= 32
    for w in p.words:
        assert encode(disasm(w, p.side_count), p.side_count) == w


def test_uart_clkdiv():
    p = peasm.assemble_file(os.path.join(PROGRAMS, "uart_tx.pe"))
    div = p.config[0] / 256
    baud = 60e6 / (div * 8)
    assert abs(baud - 115200) / 115200 < 0.001


def test_cli_formats(tmp_path):
    src = os.path.join(PROGRAMS, "uart_rx.pe")
    out = tmp_path / "o.hex"
    subprocess.run([sys.executable, os.path.join(SW, "peasm.py"), src, "-o", str(out)], check=True)
    lines = [l for l in out.read_text().splitlines() if not l.startswith("//")]
    p = peasm.assemble_file(src)
    assert [int(l, 16) for l in lines] == p.words
    js = tmp_path / "o.json"
    subprocess.run([sys.executable, os.path.join(SW, "peasm.py"), src, "-o", str(js)], check=True)
    d = json.loads(js.read_text())
    assert d["words"] == p.words and int(d["config"]["3"]) == p.config[3]
    assert peasm.Program.from_dict(d).config == p.config
    r = subprocess.run([sys.executable, os.path.join(SW, "peasm.py"), src, "--format", "py"],
                       check=True, capture_output=True, text=True)
    ns = {}
    exec(r.stdout, ns)
    assert ns["PROGRAM"]["words"] == p.words
    bad = tmp_path / "bad.pe"
    bad.write_text("nop\nset x, 40\n")
    r = subprocess.run([sys.executable, os.path.join(SW, "peasm.py"), str(bad)],
                       capture_output=True, text=True)
    assert r.returncode == 1 and "bad.pe:2: error" in r.stderr
