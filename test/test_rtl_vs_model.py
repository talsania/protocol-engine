# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
#
# Optional randomized differential test: engine 0 of the RTL against the
# reference model sw/pemodel.py, compared after every engine tick (PC, X, Y,
# ISR/OSR and counts, pins, CRC, stuff run, timeout, delay, stall, COND_SEL,
# NRZI last, flags, FIFO levels). Not part of the default run. Use:
#   cd test && make -B COCOTB_TEST_MODULES=test_rtl_vs_model [DIFF_ITERS=40 DIFF_TICKS=250 DIFF_SEED=1]
import os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sw"))
import cocotb
from cocotb.triggers import ClockCycles, FallingEdge
from test import setup, R_CLKDIV
import pemodel

N_ITERS = int(os.environ.get("DIFF_ITERS", "40"))
N_TICKS = int(os.environ.get("DIFF_TICKS", "250"))
SEED = int(os.environ.get("DIFF_SEED", "1"))


def rand_word(r):
    op = r.randrange(8)
    ds = r.choice([0, 0, 0, r.randrange(32)])
    opd = r.randrange(256)
    if op == 1 and r.random() < 0.5:      # WAIT: prefer flag/cond sources
        opd = (opd & 0x9F) | (r.choice([2, 3]) << 5)
    return (op << 13) | (ds << 8) | opd


@cocotb.test()
async def diff_random(dut):
    host = await setup(dut)
    r = random.Random(SEED)
    e = dut.user_project.u_e0
    total_ticks = 0
    for it in range(N_ITERS):
        words = [rand_word(r) for _ in range(32)]
        cfg = {
            1: r.getrandbits(28),
            2: r.getrandbits(5) | (r.getrandbits(5) << 8) | (r.getrandbits(5) << 16)
               | (r.getrandbits(1) << 24) | (r.getrandbits(3) << 25),
            3: r.getrandbits(4) | (r.getrandbits(5) << 8) | (r.getrandbits(5) << 16),
            4: r.getrandbits(2) | (r.getrandbits(3) << 4),
            5: r.getrandbits(32), 6: r.getrandbits(32), 7: r.getrandbits(32),
            8: r.getrandbits(5) | (r.getrandbits(2) << 8),
            9: r.choice([0, 0, r.randrange(1, 8)]),
            10: r.getrandbits(32), 11: r.choice([r.getrandbits(32), r.randrange(8)]),
        }
        if r.random() < 0.5:
            cfg[10] = r.randrange(6)
        gin = r.getrandbits(12)
        txw = [r.getrandbits(32) for _ in range(r.randrange(5))]
        hostflags = r.getrandbits(8)

        # model
        sh = pemodel.Shared(gpio_in=gin)
        sh.load_words(words)
        m = pemodel.Engine(sh, 0)
        m.write_cfg(0, 0x400)
        for k, v in cfg.items():
            m.write_cfg(k, v)
        m.restart()
        sh.write_flags(hostflags)
        for w in txw:
            m.push_tx(w)
        m.enabled = True
        m.nrzi_last = int(e.nrzi_last.value)   # not touched by restart

        # RTL
        await host.control(0, 0)
        await host.load(words)
        await host.cfg(0, R_CLKDIV, 0x400)
        for k, v in cfg.items():
            await host.cfg(0, k, v)
        dut.uio_in.value = gin & 0xFF
        host.set_gpio_in(gin >> 8)
        await host.control(0, 1)
        await host.flags(hostflags)
        for w in txw:
            await host.push(0, w)
        ctl = cocotb.start_soon(host.control(1))

        prev_tick = 0
        n = 0
        while n < N_TICKS:
            await FallingEdge(dut.clk)
            if prev_tick:
                m.tick()
                n += 1
                got = dict(pc=int(e.pc.value), x=int(e.x.value), y=int(e.y.value),
                           isr=int(e.isr.value), osr=int(e.osr.value),
                           isrc=int(e.isr_cnt.value), osrc=int(e.osr_cnt.value),
                           po=int(e.pin_out.value), pd=int(e.pin_dir.value),
                           crc=int(e.crc.value), run=int(e.run.value),
                           to=int(e.timeout.value), dly=int(e.delay_cnt.value),
                           st=int(e.stalled.value), cs=int(e.cond_sel.value),
                           last=int(e.nrzi_last.value),
                           flags=int(dut.user_project.flags.value),
                           txl=int(e.tx_level.value), rxl=int(e.rx_level.value))
                exp = dict(pc=m.pc, x=m.x, y=m.y, isr=m.isr, osr=m.osr,
                           isrc=m.isr_count, osrc=m.osr_count, po=m.pin_out, pd=m.pin_dir,
                           crc=m.crc, run=m.stuff_run, to=m.timeout, dly=m.delay,
                           st=int(m.stalled), cs=m.cond_sel, last=m.nrzi_last,
                           flags=sh.flags, txl=len(m.tx), rxl=len(m.rx))
                if got != exp:
                    diffs = {k: (hex(got[k]), hex(exp[k])) for k in got if got[k] != exp[k]}
                    w = words[(prev_pc) & 31]
                    msg = (f"iter {it} tick {n}: prev pc {prev_pc} word {w:04x} diffs (rtl, model) {diffs}\n"
                           f"cfg { {k: hex(v) for k, v in cfg.items()} } gin {gin:03x}")
                    assert False, msg
            prev_pc = int(e.pc.value)
            prev_tick = int(e.tick.value)
        await ctl
        total_ticks += n
    dut._log.info(f"compared {total_ticks} ticks over {N_ITERS} programs")
