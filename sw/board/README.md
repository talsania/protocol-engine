# sw/board: running the protocol engine from the Tiny Tapeout demo board

`pe_loader.py` is a MicroPython script for the RP2350 on the Tiny Tapeout demo
board (tt-micropython-firmware). It selects `tt_um_talsania_protocol_engine`, clocks it,
bit-bangs the host SPI port (docs/isa.md section 3) on `ui_in[2:0]` / `uo_out[0]`,
and offers one function per host command plus `load()` and `demo()`.

## Copy and run

With [mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html)
and the board connected over USB:

```sh
mpremote cp sw/board/pe_loader.py :pe_loader.py
mpremote exec "import pe_loader as pe; pe.init(); pe.demo()"
```

Or in the REPL (`mpremote repl`):

```python
import pe_loader as pe
pe.init()                       # select design, start clock, reset
pe.load([0xE081, 0xFF01, 0xFF00, 0x0001],
        {0: {"CLKDIV": 0xFFFF00, "PINCTRL": 0x180}}, enable_mask=1)
pe.read_status()
pe.push_tx(0, 0x55); pe.pop_rx(0)
pe.set_gpio_inputs(0b0001)      # drive GPIO 8 input (ui_in[4])
```

`demo()` loads a 4-word program into engine 0 that toggles GPIO 8 (`uo_out[4]`,
visible on the demo board's 7-segment display / output LEDs) and prints STATUS.

To load programs built with the assembler, copy `sw/pe_host.py` and `sw/peasm.py`
as well and use `pe_host.Host(pe_loader.transfer)`; `transfer(bytes) -> bytes`
has the signature `Host` expects. (Not tried on MicroPython.)

## What is unverified

Nothing here has been run on hardware or under MicroPython. In particular
(each is marked `SDK-CHECK` in the source, all inside the `_Sdk` class):

- `from ttboard.demoboard import DemoBoard` and `DemoBoard.get()` vs `DemoBoard()`.
- Setting RP control of `ui_in`: `tt.mode = RPMode.ASIC_RP_CONTROL` (may instead
  be configured in the firmware's `config.ini`).
- Project selection by name: `getattr(tt.shuttle, "tt_um_talsania_protocol_engine").enable()`;
  the real shuttle name may differ (e.g. a prefix), and newer firmware may offer
  `tt.shuttle.find()` / `tt.shuttle.has()`.
- `tt.clock_project_PWM(60_000_000)`: the RP2350 PWM divides the system clock,
  so 60 MHz is exact only when the system clock is a multiple of it (120 or
  180 MHz); otherwise the SDK picks the nearest rate or refuses. Check the rate
  the SDK reports (it is printed by `init()`), and adjust any CLKDIV-based
  baud rates to the real clock. The host SPI protocol itself works at any
  clock as long as SCK stays at or below clk/8, which bit-banging from
  MicroPython easily satisfies down to a few MHz of project clock.
- `tt.clock_project_stop()` and `tt.reset_project(True/False)`.
- Pin access: `tt.ui_in.value = byte` / `tt.uo_out.value` (newer firmware) with
  a fallback to `tt.input_byte` / `tt.output_byte` (older firmware).
- Speed: every SCK edge is a MicroPython call through the SDK, so one 5-byte
  frame takes on the order of a millisecond. If that is too slow, replace
  `_Sdk.write_ui` / `_Sdk.read_uo` with direct `machine.Pin` or SIO register
  access once the RP2350 GPIO numbers of `ui_in[2:0]` and `uo_out[0]` are
  confirmed from the demo board schematic.
- Whether `uio` pins are left as inputs on the RP2350 side (the SDK's
  `uio_oe_pico` setting) so they do not fight the design's GPIO 0..7.
