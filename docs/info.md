## How it works

Protocol Engine is a small programmable I/O block. Four engines (E0 to E3) run
short programs from one shared program memory of 32 words x 16 bits, and each
engine drives and samples a window of 12 GPIO pins. A program describes one
wire protocol, so the same silicon can speak UART, SPI, I2C, a USB low-speed
style NRZI line, or a protocol that did not exist at tapeout. Changing protocol
means loading a new program over the host port, not changing the chip.

Each engine has:

- a 16-bit instruction set with JMP, WAIT, IN, OUT, PUSH/PULL, MOV, FLAG/SYNC and SET
- optional side-set bits, so one instruction can also drive a clock pin
- a fractional clock divider (16.8 fixed point), so baud rates are exact enough for UART
- input and output shift registers with auto push and auto pull
- 2-word TX and RX FIFOs of 32 bits to the host
- line coding in hardware: NRZI encode and decode with bit stuffing
- a timeout timer and open-drain mode for I2C
- on engine 0 only, a CRC unit (up to 8 bits per instruction)
- 8 flags shared by all engines and the host, for handshakes between engines

The host (for example the RP2350 on the Tiny Tapeout demo board) talks to the
chip over SPI mode 0. It writes program words and configuration registers,
pushes data into the TX FIFOs, pops data from the RX FIFOs, and reads a status
word. HOST_IRQ goes high when any RX FIFO has data or a host-facing flag is set.

The full instruction set, the register map and the host commands are in
[isa.md](isa.md) in this folder.

### Pins

| Pin | Use |
|---|---|
| ui_in[0] | HOST_SCK |
| ui_in[1] | HOST_CS_N |
| ui_in[2] | HOST_MOSI |
| ui_in[7:4] | GPIO 8 to 11 input |
| uo_out[0] | HOST_MISO |
| uo_out[1] | HOST_IRQ |
| uo_out[2] | E0 running |
| uo_out[3] | any engine stalled |
| uo_out[7:4] | GPIO 8 to 11 output |
| uio[7:0] | GPIO 0 to 7 (bidirectional) |

### Host commands

| Command | Data | Action |
|---|---|---|
| 0x00 + a | 2 bytes in | write program word a |
| 0x20 + a | 2 bytes out | read program word a |
| 0x40 + (e << 4) + r | 4 bytes in | write config register r of engine e |
| 0x80 + e | 4 bytes in | push a word into engine e's TX FIFO |
| 0xC0 + e | 4 bytes out | pop a word from engine e's RX FIFO |
| 0xE0 | 4 bytes out | read status |
| 0xE1 | 2 bytes out | read GPIO input levels |
| 0xF0 | 1 byte in | engine enable [3:0], restart [7:4] |
| 0xF1 | 1 byte in | write the host flags |

The example programs assume a 60 MHz clock. The design is signed off at 33 MHz in the
worst (slow, hot) corner; at room temperature its slowest path is about 15 ns, so 60 MHz
works. Below 60 MHz, scale each program's CLKDIV by the clock ratio. Keep HOST_SCK at or below clk/8 (7.5 MHz). Restarting an
engine empties its FIFOs, so restart first and push data after.

## How to test

1. Write a program in the assembly language, or start from one in `sw/programs`
   (UART TX and RX, SPI master mode 0, I2C master, NRZI line coder).
2. Assemble it: `python3 sw/peasm.py sw/programs/uart_tx.pe -o uart_tx.hex`.
3. From the demo board, disable the engine (0xF0 with 0x00), write the program
   words and the config registers, restart it, push data, then enable it.
   `sw/board/pe_loader.py` is a MicroPython loader for the demo board.
4. For UART TX on GPIO 0, connect uio[0] to a USB serial adapter at 115200 baud
   and push bytes with 0x80. The bytes appear in the terminal.

In simulation (from the `test` folder):

- `make -B`: smoke tests of the host port and the engines
- `make -B COCOTB_TEST_MODULES=test_protocols`: UART, SPI, I2C and NRZI end to end,
  including all four engines running at once
- `make -B COCOTB_TEST_MODULES=test_rtl_vs_model`: random programs checked against
  the Python reference model

## External hardware

- The Tiny Tapeout demo board (its RP2350 acts as the host)
- Whatever the program talks to: for example a USB serial adapter for UART,
  an SPI flash or sensor, or an I2C device with pull-up resistors on SDA and SCL
  (an I2C PMOD works)
