# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
"""pe_loader - load and drive tt_um_talsania_protocol_engine from the Tiny Tapeout demo board.

MicroPython, for the RP2350 demo board running the tt-micropython-firmware SDK.
Bit-bangs the host SPI port of docs/isa.md section 3 on the project's input pins:

    ui_in[0] = HOST_SCK   ui_in[1] = HOST_CS_N   ui_in[2] = HOST_MOSI
    uo_out[0] = HOST_MISO uo_out[1] = HOST_IRQ
    ui_in[7:4] = GPIO 8..11 inputs (kept in a shadow, see set_gpio_inputs())

Usage on the board (REPL or a script):

    import pe_loader as pe
    pe.init()                 # select the design, clock it, reset it
    pe.demo()                 # blink GPIO 8 (uo_out[4]) from engine 0

    pe.load([0xE081, 0xFF01, 0xFF00, 0x0001],
            {0: {"CLKDIV": 0xFFFF00, "PINCTRL": 0x180}}, enable_mask=0b0001)
    print(pe.read_status())

`transfer(bytes) -> bytes` has the signature that sw/pe_host.py's Host class
expects, so `Host(pe_loader.transfer)` also works if pe_host.py (and peasm.py)
are copied to the board as well (not tested on MicroPython).

UNVERIFIED: nothing in this file has been run on hardware or on MicroPython.
Every call into the SDK is marked "SDK-CHECK" and must be checked against the
tt-micropython-firmware documentation / source for the firmware version on the
board. The SDK access is concentrated in the _Sdk class so it is easy to fix.
"""

import time

DESIGN = "tt_um_talsania_protocol_engine"
CLOCK_HZ = 60_000_000  # design target; see _Sdk.clock() about what you really get

# Engine config register numbers (docs/isa.md section 4)
CFG = {
    "CLKDIV": 0, "PINCTRL": 1, "EXECCTRL": 2, "SHIFTCTRL": 3, "LINECTRL": 4,
    "CRC_POLY": 5, "CRC_INIT": 6, "CRC_CHECK": 7, "CRC_CTRL": 8, "TIMER": 9,
    "X": 10, "Y": 11,
}


class _Sdk:
    """Thin wrapper around the tt-micropython-firmware DemoBoard object.

    Every method here is a guess at the SDK API (see SDK-CHECK comments).
    """

    def __init__(self):
        # SDK-CHECK: module path and accessor. Older firmware used DemoBoard()
        # directly; newer firmware offers the DemoBoard.get() singleton.
        from ttboard.demoboard import DemoBoard
        try:
            self.tt = DemoBoard.get()
        except AttributeError:
            self.tt = DemoBoard()
        self.tt_mode_set = False

    def select(self, name):
        tt = self.tt
        # SDK-CHECK: the RP2350 must drive ui_in. In the firmware this is the
        # ASIC_RP_CONTROL mode (ttboard.mode.RPMode); the attribute may be
        # tt.mode = RPMode.ASIC_RP_CONTROL, or set in config.ini instead.
        try:
            from ttboard.mode import RPMode
            tt.mode = RPMode.ASIC_RP_CONTROL
            self.tt_mode_set = True
        except Exception as e:  # keep going; config.ini may already do this
            print("pe_loader: could not set RP control mode:", e)
        # SDK-CHECK: project lookup. tt.shuttle.<name> is the documented form;
        # getattr() is used because the name is a variable here.
        # Some firmware versions also offer tt.shuttle.find(name) / tt.shuttle.has(name).
        proj = getattr(tt.shuttle, name)
        proj.enable()  # SDK-CHECK: enable() selects the project in the TT mux
        return proj

    def clock(self, hz):
        # SDK-CHECK: tt.clock_project_PWM(hz) starts a PWM clock on the project
        # clock pin. The RP2350 PWM output is the system clock divided by an
        # integer/fractional divider and wrap count, so 60 MHz is only exact if
        # the system clock is a multiple of it (e.g. 120 or 180 MHz); otherwise
        # the SDK picks the nearest achievable rate (or refuses rates above
        # sysclk/2). Fractional PWM dividers also add jitter. Read back the real
        # rate if the SDK offers it (e.g. tt.clock_project_PWM returns a value or
        # a tt.project_clk... attribute exists) and print it.
        r = self.tt.clock_project_PWM(hz)
        return r

    def clock_stop(self):
        # SDK-CHECK: name of the "stop project clock" call.
        try:
            self.tt.clock_project_stop()
        except AttributeError:
            pass

    def reset(self, cycles_ms=2):
        # SDK-CHECK: tt.reset_project(True/False) drives rst_n (True = in reset).
        self.tt.reset_project(True)
        time.sleep_ms(cycles_ms)
        self.tt.reset_project(False)

    def write_ui(self, value):
        # SDK-CHECK: newer firmware: tt.ui_in.value = byte (also tt.ui_in[bit] = v);
        # older firmware: tt.input_byte = byte.
        tt = self.tt
        try:
            tt.ui_in.value = value
        except AttributeError:
            tt.input_byte = value

    def read_uo(self):
        # SDK-CHECK: newer firmware: tt.uo_out.value; older: tt.output_byte.
        tt = self.tt
        try:
            return int(tt.uo_out.value)
        except AttributeError:
            return tt.output_byte


_sdk = None
_ui = 0b0000_0010  # shadow of ui_in: SCK=0, CS_N=1, MOSI=0, GPIO 8..11 inputs = 0
_HALF_US = 0  # extra delay per SCK half period; MicroPython is already far below clk/8


def _put():
    _sdk.write_ui(_ui)


def _set(bit, v):
    global _ui
    if v:
        _ui |= 1 << bit
    else:
        _ui &= ~(1 << bit)


def set_gpio_inputs(nibble):
    """Set the GPIO 8..11 input pins (ui_in[7:4]) without disturbing the SPI pins."""
    global _ui
    _ui = (_ui & 0x0F) | ((nibble & 0xF) << 4)
    _put()


def init(clock_hz=CLOCK_HZ, name=DESIGN):
    """Select the design, start its clock, idle the host SPI pins and reset it."""
    global _sdk
    _sdk = _Sdk()
    _sdk.select(name)
    _put()  # CS_N high before anything else
    got = _sdk.clock(clock_hz)
    print("pe_loader: requested clock", clock_hz, "Hz; SDK returned", got)
    _sdk.reset()
    _put()


def transfer(data):
    """One SPI mode 0 frame: send `data` (bytes/list), return the bytes read.

    MOSI is set while SCK is low, MISO is read just before SCK rises (it was
    updated by the design after the previous falling edge). Each pin write is a
    MicroPython call, so SCK is a few hundred kHz at most: far below clk/8.
    """
    out = bytearray()
    _set(0, 0)
    _set(1, 0)  # CS_N low
    _put()
    for byte in bytes(data):
        rx = 0
        for i in range(7, -1, -1):
            _set(0, 0)
            _set(2, (byte >> i) & 1)
            _put()
            if _HALF_US:
                time.sleep_us(_HALF_US)
            rx = (rx << 1) | (_sdk.read_uo() & 1)
            _set(0, 1)  # SCK rising: design samples MOSI
            _put()
            if _HALF_US:
                time.sleep_us(_HALF_US)
        out.append(rx)
    _set(0, 0)
    _put()
    _set(1, 1)  # CS_N high ends the frame
    _set(2, 0)
    _put()
    return bytes(out)


# ---- commands (docs/isa.md section 3) ------------------------------------

def write_prog(addr, words):
    """Write program word(s) from `addr` (int or list of 16-bit words)."""
    if isinstance(words, int):
        words = [words]
    for i, w in enumerate(words):
        transfer([0x00 | ((addr + i) & 31), (w >> 8) & 0xFF, w & 0xFF])


def read_prog(addr):
    r = transfer([0x20 | (addr & 31), 0, 0])
    return (r[1] << 8) | r[2]


def _be4(v):
    v &= 0xFFFFFFFF
    return [(v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF]


def write_cfg(engine, reg, value):
    if isinstance(reg, str):
        reg = CFG[reg.upper()]
    transfer([0x40 | ((engine & 3) << 4) | (reg & 15)] + _be4(value))


def push_tx(engine, word):
    transfer([0x80 | (engine & 3)] + _be4(word))


def pop_rx(engine):
    r = transfer([0xC0 | (engine & 3), 0, 0, 0, 0])
    return (r[1] << 24) | (r[2] << 16) | (r[3] << 8) | r[4]


def read_status():
    r = transfer([0xE0, 0, 0, 0, 0])
    w = (r[1] << 24) | (r[2] << 16) | (r[3] << 8) | r[4]
    return {
        "raw": w,
        "enabled": w & 0xF,
        "rx_not_empty": (w >> 4) & 0xF,
        "tx_full": (w >> 8) & 0xF,
        "stalled": (w >> 12) & 0xF,
        "flags": (w >> 16) & 0xFF,
        "timeout": (w >> 24) & 0xF,
    }


def read_gpio():
    r = transfer([0xE1, 0, 0])
    return (r[1] << 8) | r[2]


def control(enable_mask, restart_mask=0):
    transfer([0xF0, (enable_mask & 0xF) | ((restart_mask & 0xF) << 4)])


def write_flags(flags):
    transfer([0xF1, flags & 0xFF])


def irq():
    """HOST_IRQ (uo_out[1])."""
    return (_sdk.read_uo() >> 1) & 1


def load(words, configs=None, base=0, enable_mask=None, verify=True):
    """Stop all engines, write the program and configs, optionally start engines.

    words:   list of 16-bit program words, written from `base`.
    configs: {engine: {reg (number or CFG name): value}}.
    enable_mask: engines to restart and enable after loading (None = leave stopped).
    verify:  read the program back and raise if it differs.
    """
    control(0, 0)
    write_prog(base, words)
    if verify:
        for i, w in enumerate(words):
            got = read_prog((base + i) & 31)
            if got != (w & 0xFFFF):
                raise RuntimeError("program verify failed at %d: %04x != %04x" % ((base + i) & 31, got, w))
    for e, regs in (configs or {}).items():
        for r, v in regs.items():
            write_cfg(e, r, v)
    if enable_mask is not None:
        control(enable_mask, enable_mask)


# Demo: engine 0 toggles GPIO 8 (uo_out[4]) slowly.
#   0: SET PINDIRS, 1        0xE081
#   1: SET PINS, 1  [31]     0xFF01
#   2: SET PINS, 0  [31]     0xFF00
#   3: JMP 1                 0x0001
# PINCTRL: SET_BASE = 8, SET_COUNT = 1 -> 0x180.
# CLKDIV: integer 0xFFFF -> one tick per 65535 clocks (~1.1 ms at 60 MHz), so
# each half period is 32 ticks (~35 ms at 60 MHz; slower if the clock is lower).
DEMO_PROGRAM = [0xE081, 0xFF01, 0xFF00, 0x0001]
DEMO_CONFIG = {0: {"CLKDIV": 0xFFFF00, "PINCTRL": 0x180}}


def demo(seconds=5):
    """Load DEMO_PROGRAM into engine 0, run it, and print STATUS / GPIO 8."""
    if _sdk is None:
        init()
    load(DEMO_PROGRAM, DEMO_CONFIG, enable_mask=0b0001)
    t_end = time.ticks_add(time.ticks_ms(), seconds * 1000)
    while time.ticks_diff(t_end, time.ticks_ms()) > 0:
        uo = _sdk.read_uo()
        print("GPIO8 =", (uo >> 4) & 1, "status =", read_status())
        time.sleep_ms(250)
    control(0, 0)
