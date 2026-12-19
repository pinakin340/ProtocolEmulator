![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# Programmable Protocol Emulator

A Tiny Tapeout chip (IHP CMOS5L, 8x4 tiles, 60 MHz) that learns a serial protocol after it is made. You load a short
program over SPI and the pins speak UART, SPI, I2C or low-speed USB. Load another one and they speak JTAG or 1-Wire.

Made for the Jane Street protocol emulator ASIC competition.

## What it speaks

| Protocol | Rate tested | Program | Planned in the hardware? |
|---|---|---|---|
| UART, full duplex | 115200 baud | `uart_tx`, `uart_fd`: 3 and 4 words | yes |
| SPI controller, all 4 modes | 5 MHz | `spi_master` | yes |
| I2C controller, with clock stretching | 400 kHz | `i2c_master` | yes |
| USB low-speed host packets | 1.5 Mb/s | `usb_fw` | yes |
| **JTAG**: IDCODE, IR and DR scans | 3.75 MHz | `jtag`: 71 words | **no** |
| **ARM SWD**: read, write, WAIT and FAULT | 3.75 MHz | `swd`: 63 words | **no** |
| **WS2812** LEDs | 800 kHz | `ws2812`: 8 words | **no** |
| **1-Wire** controller | standard speed | `onewire`: 34 words | **no** |
| **DMX512** transmit | 250 kb/s | `dmx512`: 10 words | **no** |
| **PS/2** keyboard receive | 10 to 16.7 kHz | `ps2_rx`: 6 words | **no** |

The last six were written after the hardware was finished. None of them needed a change to it.

## How it works

Most programmable I/O blocks run an instruction for every bit. This one runs an instruction for every **frame**.
A tiny engine executes the program (`XF` sends or receives a whole frame, `WAIT` waits, `SET` drives a line), and two framers do
the work inside each bit: clock phase, start, stop and parity bits, NRZI, bit stuffing, CRC, clock stretching. That is why a
UART transmitter is 3 instructions, and why one slow engine can keep up with USB.

```
 host SPI --> bridge --> registers, program memory (128 words), 16-word buffer
                              |
                              v
                        engine (1 instruction per clock)
                         |            |
                     Tx framer    Rx framer  --- CRC unit
                         |            |
                         +-- pin mux -+--> 12 pads (push-pull or open drain)
```

## Try it

```sh
pip install -r test/requirements.txt        # also needs Icarus Verilog 12 or later and make
cd test && make                             # all 33 chip-level tests
make TESTS=test_signalling                  # only WS2812, 1-Wire, DMX512 and PS/2
bash ../tb/run.sh                          # 30 block and engine tests, about 3 minutes; or name one: tb_crc_unit
python ../tools/peasm.py ../firmware/uart_tx.pasm -o /tmp/uart_tx.hex     # assemble a program
```

The GDS is built by the `gds` workflow on every push.

## Read more

| | |
|---|---|
| [docs/info.md](docs/info.md) | Pins and a first test on real hardware |
| [docs/writeup.md](docs/writeup.md) | Why it is built this way, how it was verified, what does not work, how AI was used |
| [docs/02_architecture_spec.md](docs/02_architecture_spec.md) | Specification: registers, instruction set, timing |
| [docs/05_programming_guide.md](docs/05_programming_guide.md) | How to write a program |
| [docs/03_assembler.md](docs/03_assembler.md) | Assembler reference |
| [docs/06_verification_report.md](docs/06_verification_report.md) | Every test, bug and known gap |
| [docs/reports/asic/](docs/reports/asic/) | Timing, layout and precheck results of the last local build |
| `firmware/` | Every program, each with its host contract in the header |
| `test/` | Tests at the chip pins (cocotb) and the host library `pe.py` |
| `tb/` | Tests of each block and of the engine, with the bus models |

`src/*.v`, `firmware/`, `tools/`, `tb/` and the numbered documents are exported from the development workspace.

## Licence

Apache 2.0, see [LICENSE](LICENSE).
