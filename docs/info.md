## How it works

A small programmable engine plays the role of a serial protocol controller. The protocol is not in the hardware: it is a
program of up to 128 16-bit words plus a few configuration registers, both loaded after power-up over SPI. Change the
program and the same pins speak another protocol.

The work is split so that a program stays short:

| Part | Does |
|---|---|
| Engine (step decoder) | Runs the program, one instruction per clock. `XF` moves a whole frame, `WAIT` waits for a pin, a time or an event, `SET` drives lines |
| Tx and Rx framers | Handle every bit of a frame: bit order, start, stop and parity bits, clock phase, NRZI, bit stuffing, differential output, clock stretching, arbitration, resynchronisation, majority sampling |
| CRC unit | Any polynomial up to 16 bits, two profiles |
| Tick generator | Sets the time unit, 1 to 65535 clocks |
| Message buffer | 16 words, split between transmit and receive |
| Pin mux | Any line to any of 12 pads, push-pull or open drain, with invert |
| SPI host port | Gives the host all registers, the program memory and the buffer |

`docs/02_architecture_spec.md` is the full specification (registers, instruction set, timing). `docs/05_programming_guide.md`
shows how to write a program, `docs/03_assembler.md` describes the assembler `tools/peasm.py`.

## How to test

The program and all settings are lost when the design is deselected or reset, so load them again each time it is selected.

Clock: 60 MHz. The host port is SPI mode 0, MSB first, at most 6 MHz, in 16-bit words: one command word
(bit 15 = write, bit 14 = auto-increment, bits 9:0 = address), then data words.

1. **Link check.** Read address 0x004. The answer is 0x5045, and the same value appears on MISO during every command word.
2. **UART at 115200 baud on `uio[0]`:**

| Write to | Value | Meaning |
|---|---|---|
| 0x020 | 0x0020 | Tick every 65 clocks |
| 0x021 | 0x0001 | Start the tick generator |
| 0x030 | 0x0697 | 8 data bits, LSB first, start bit, 1 stop bit |
| 0x032 | 0x1007 | 8 ticks per bit, sample at tick 4 |
| 0x050 | 0x0001 | PAD0 (`uio[0]`) carries the data line |
| 0x100 to 0x102 | 0x1111, 0x3800, 0x4001 | The program, `firmware/uart_tx.pasm` assembled |
| 0x000 | 0x0001, then 0x0003 | Enable, then run |
| 0x060 | 0x0048 | Send "H" |

`test/pe.py` holds the same steps as reusable Python functions, and `test/` has a working example for every protocol.

## External hardware

None for the link check. A 3.3 V USB-UART adapter, or any device for the protocol you load. Open-drain buses such as I2C and
1-Wire need their usual pull-up resistors.
