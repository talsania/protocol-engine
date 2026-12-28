![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Protocol Engine

Four programmable pin engines on one Tiny Tapeout chip (IHP 130 nm, 8x4 tiles).
Each engine runs a short program that implements a wire protocol, so the chip can
be reprogrammed to speak UART, SPI, I2C, NRZI line codes or new protocols after
tapeout.

- [Datasheet page: how it works, pins, how to test](docs/info.md)
- [Instruction set and register map](docs/isa.md)
- [Verification: what is tested and how](docs/verification.md)
- [Assembler, reference model and example programs](sw/README.md)

## Repository layout

| Folder | Contents |
|---|---|
| `src/` | Verilog: top module `tt_um_talsania_protocol_engine`, engines, host SPI port, FIFOs, CRC |
| `test/` | cocotb testbench: smoke tests, protocol tests, random tests against the model |
| `sw/` | Python assembler `peasm.py`, host driver, reference model, example programs, pytest suite |
| `sw/board/` | MicroPython loader for the Tiny Tapeout demo board |
| `docs/` | Datasheet page, the instruction set specification and the verification write-up |

## Running the tests

```
cd test && make -B
cd test && make -B COCOTB_TEST_MODULES=test_protocols
cd test && make -B COCOTB_TEST_MODULES=test_rtl_vs_model
python3 -m pytest -q sw/tests
```

These need Icarus Verilog, cocotb 2.1 and pytest.

## Author

Krishang Talsania

- GitHub: [github.com/talsania](https://github.com/talsania)
- Email: [talsania.k@outlook.com](mailto:talsania.k@outlook.com)

## Credits

Built on the [Tiny Tapeout](https://tinytapeout.com) Verilog project template,
using the IHP open source PDK and the LibreLane flow.

## License

Apache 2.0. See [LICENSE](LICENSE).
