# Protocol Emulator engine assembler (`peasm.py`)

| | |
|---|---|
| Document | PE-ASM-001 |
| Tool | `tools/peasm.py` (dependency-free Python 3) |
| Tests | `tools/test_peasm.py` (`python -I test_peasm.py`) |
| ISA reference | PE-ARCH-001 section 7 (the encodings there are normative; this tool follows them) |

`peasm.py` turns a `.pasm` source file into the 16-bit program image that is loaded into the
Protocol Program Memory (128 words by default). It is deliberately small: one instruction is one
word, there are no macros, and every encoding is a direct transcription of the spec table.

## 1. Command line

```
python -I peasm.py in.pasm -o out.hex [-l listing.lst] [--words N] [--depth D] [--verilog out.vh]
```

| Option | Meaning |
|---|---|
| `-o out.hex` | Output image: one 4-digit hex word per line (upper case), no address markers, `$readmemh` compatible. Lines end with LF on every platform. Default: input name with `.hex`. |
| `-l file` | Listing: `AAA  HHHH  <source line>` (address, word, original text). Label/`.org` lines show the address only; comment lines are copied as they are. |
| `--words N` | Pad the image with `NOP` (0x0000) up to exactly `N` words. Error if the program is longer than `N` or `N` exceeds the depth. |
| `--depth D` | Program memory depth used for address checking (default 128 = `2**PM_AW`). `JMP`/`CALL` targets and the program size must fit. |
| `--verilog file` | Writes `pm_word[i] = 16'hxxxx;` lines, one per image word, for inclusion inside a testbench `initial` block or task. |

Exit code 0 on success, 1 on any error. On an assembly error no output file is written or
touched (a file left over from an earlier successful run stays as it was, so check the exit code in
build scripts), and every error is reported as `file:LINE: error: message` (all errors in the file
are listed, not only the first). An unreadable or non-UTF-8 source and an unwritable output also
give a one-line message and exit code 1.

From Python: `peasm.assemble(text, depth=128, pad_words=None)` returns an object with `.words`,
`.listing` and `.symbols`, or raises `peasm.AsmFailed` (with `.errors`).

## 2. Source syntax

* One statement per line; optional labels in front (`name:`; several allowed, also alone on a line).
* Comments start with `;`, `#` or `//` and run to the end of the line.
* Mnemonics, register names, flag names, line names and option names are case-insensitive.
  Labels and `.equ` symbols are case-sensitive (`[A-Za-z_][A-Za-z0-9_]*`).
* Numbers: decimal `10`, hex `0x1F`, binary `0b1010`; `_` may be used as a digit separator.
* **Constant expressions** are accepted wherever a number is: `+ - * | & ^ ~ << >>` and
  parentheses, with C precedence (`*` binds tighter than `+ -`, then `<< >>`, then `&`, `^`, `|`).
  Symbols (labels and `.equ` names) may be used, e.g. `JMP loop+1`, `LD X, (NBITS-1)|0x10`.
  Spaces are fine inside expressions, except in the operands that are lists of items: `XF`
  (`TX=`, `RX=`, `P=`, `N=` values), the named `SET line=val` form, `MOV` and `PULL`/`PUSH`, where a space
  separates items (spaces around `=` are allowed there, e.g. `XF N = 8`, but not inside the value).
  `CTL` accepts a space separated list of flag names or plain numbers, or one expression such as
  `CTL 0x10 | 0x20`.

### Directives

| Directive | Effect |
|---|---|
| `.equ NAME value` | Define a constant (a comma after `NAME` is allowed). The value may use earlier symbols only. |
| `.org addr` | Move the location counter forward to `addr`; the gap is filled with `NOP` (0x0000). `addr` must be >= the current address and <= the depth, and must be computable from earlier symbols. |
| `.word value` | Emit a raw 16-bit word (`-32768 .. 65535`). Useful for data tables or for opcodes the assembler does not know (e.g. to test the illegal-opcode fault `0xB000`). |

Labels may be forward-referenced by `JMP`, `CALL` and `.word`, but not by `.equ` and `.org`.

## 3. Instruction reference

All instructions are 16 bits and execute in one `clk` cycle unless noted (spec section 7).
`[15:12]` is the opcode. The "cycles" column counts from fetch to retire without any stall.

### 3.1 NOP, HALT, RET

```
NOP   0000 xxxx xxxx xxxx    -> 0x0000     1 cycle
RET   1010 xxxx xxxx xxxx    -> 0xA000     1 cycle   PC <- LR
HALT  1111 xxxx xxxx xxxx    -> 0xF000     1 cycle   engine stops, ENG_HALT IRQ
```
No operands. Opcodes 0xB-0xE are illegal (fault, halt, ENG_FAULT IRQ); emit them with `.word`.

### 3.2 SET - drive logical lines

```
SET   0001 mmmm llll oooo
           |    |    +-- oe[3:0]   output enable per line
           |    +------- lvl[3:0]  level per line
           +------------ mask[3:0] lines changed (others keep their state)
Logical line bit order: bit0 = L0 = DAT, bit1 = L1 = AUX, bit2 = L2 = CLK, bit3 = L3 = CS
```
Named form `SET line=val[, line=val ...]` (commas or spaces between items), `line` in
`DAT AUX CLK CS` (or `L0..L3`), `val`:

| val | lvl | oe | meaning |
|---|---|---|---|
| `0` | 0 | 1 | drive low |
| `1` | 1 | 1 | drive high |
| `Z` | 1 | 0 | released (the reset state of DAT, AUX and CLK; CS resets to level 0, oe 0; for open-drain pads this is the "1") |

Raw form `SET mask, lvl, oe` (three expressions, each 0..15), for cases the named form cannot
express, such as lvl=0 with oe=0.

Examples: `SET DAT=0` = 0x1101; `SET DAT=Z, CLK=Z` = 0x1550; `SET CS=1` = 0x1888; `SET 5, 4, 5` = 0x1545.
Cycles: 1. A line may appear only once per `SET`.

### 3.3 WAIT - stall until a condition

```
WAIT  0010 sss p aaaaaaaa
           |   | +-- arg[7:0]
           |   +---- pol (PIN only, else 0)
           +-------- source
```

| Syntax | sss | arg | Completes when |
|---|---|---|---|
| `WAIT TICKS n` | 0 | n = 0..255 | n BRG ticks have elapsed |
| `WAIT CELLS n` | 1 | n = 0..255 | n x CELL ticks have elapsed |
| `WAIT PIN pad, pol` | 2 | pad = 0..15 (arg[3:0]), `pol` -> bit 8 | synchronized pad `pad` == `pol` |
| `WAIT TXNE` | 3 | 0 | TX FIFO not empty |
| `WAIT TXIDLE` | 4 | 0 | Tx framer idle and nothing queued |
| `WAIT IRQCLR n` | 5 | n = 0..3 (arg[1:0]) | the host has cleared engine IRQ n |
| `WAIT CYCLES n` | 6 | n = 0..255 | n `clk` cycles have elapsed |
| `WAIT RXIDLE` | 7 | 0 | Rx framer idle |

Cycles: 1 + wait. An argument of 0 for TICKS/CELLS/CYCLES completes in 1 cycle.
`pol` defaults to 1 when `WAIT PIN pad` is written without it (documented extension; write it
explicitly in shared code). `WAIT TXNE`, `TXIDLE` and `RXIDLE` take no operand.

### 3.4 XF - transfer frame

```
XF    0011 T R ss dd P C nnnn
           | | |  |  | | +-- bit count (0 = profile nbits, else 1..15)
           | | |  |  | +---- crc_en: each data bit of this frame feeds the CRC unit
           | | |  |  +------ profile: 0 = FMT0, 1 = FMT1
           | | |  +--------- rx destination: 0 RX FIFO, 1 X, 2/3 discard
           | | +------------ tx source: 0 TX FIFO, 1 X, 2 ADR, 3 CRC
           | +-------------- rx_en
           +---------------- tx_en
```
Operands (space or comma separated, any order, each at most once):

| Operand | Effect |
|---|---|
| `TX=FIFO`, `TX=X`, `TX=ADR`, `TX=CRC` | sets T=1 and ss (0, 1, 2, 3). Absent: T=0, ss=0 |
| `RX=FIFO`, `RX=X`, `RX=DROP` | sets R=1 and dd (0, 1, 2). Absent: R=0, dd=0 |
| `P=0`, `P=1` | profile (default 0) |
| `CRC` | sets C |
| `N=0..15` | bit count; 0 (the default) means "use the profile's nbits". The spec calls the useful range 1..15; 0 is accepted because it is the encoding of "profile default". |

A bare `XF` (= 0x3000) is a clock-only sync frame (T=0, R=0: sends all ones).
Behaviour (queueing, lockstep Rx arming, `TX=CRC` capture at frame start, async arm, EOP
clearing) is specified in spec section 7; cycles: 1 + stall.

Examples: `XF TX=FIFO` = 0x3800; `XF TX=X CRC N=8` = 0x3918; `XF RX=X N=1` = 0x3441;
`XF TX=ADR, RX=X, P=1, CRC, N=15` = 0x3E7F.

### 3.5 JMP - conditional jump

```
JMP   0100 cccc aaaaaaaa      cccc = condition, aaaaaaaa = target address (0..255, and < PM depth)
```
Syntax: `JMP [cond,] target` (the comma after `cond` is optional). `target` is a label or an
expression. No condition means `ALWAYS`. Cycles: 1.

| cccc | Mnemonic | Taken when |
|---|---|---|
| 0 | `ALWAYS` | always |
| 1 | `XZ` | X == 0 |
| 2 | `XNZ` | X != 0 |
| 3 | `XDEC` | X != 0, then X <- X-1 (decrement happens whether taken or not) |
| 4 | `YDEC` | Y != 0, then Y <- Y-1 |
| 5 | `XEQY` | X == Y |
| 6 | `XNEY` | X != Y |
| 7 | `DATH` | DAT_IN == 1 |
| 8 | `DATL` | DAT_IN == 0 |
| 9 | `TXE` | TX FIFO empty |
| 10 | `TXNE` | TX FIFO not empty |
| 11 | `RXERR` | sticky RXERR flag (parity, framing, stuff, overrun) |
| 12 | `CRCBAD` | CRC register != residue |
| 13 | `ARB` | sticky arbitration-lost flag |
| 14 | `TMO` (alias `TIMEOUT`) | sticky timeout flag |
| 15 | `EOP` | sticky end-of-packet flag |

A label may have the same name as a condition (e.g. `eop:`): `JMP eop` then jumps to the label,
while `JMP EOP, eop` is the conditional form. The ambiguous spelling `JMP eop target` is read as a
condition plus target, so avoid such names.

### 3.6 LD - load immediate

```
LD    0101 xxx r iiiiiiii     r = 0: X, r = 1: Y; imm8 is zero-extended
```
`LD X, imm8` / `LD Y, imm8`, `imm8` 0..255. Cycles: 1. Example: `LD Y, 0xFF` = 0x51FF.

### 3.7 PULL, PUSH, MOV - data movement

```
MOV   0110 ffff xxxxxxxx
```

| Syntax | f | Effect | Cycles |
|---|---|---|---|
| `PULL` (or `PULL X`) | 0 | TX FIFO -> X; stalls while the FIFO is empty | 1 + stall |
| `PUSH` (or `PUSH X`) | 1 | X -> RX FIFO; stalls while full | 1 + stall |
| `MOV X, Y` | 2 | X <- Y | 1 |
| `MOV Y, X` | 3 | Y <- X | 1 |
| `MOV X, ADR` | 4 | X <- ADR register | 1 |

Codes 5..15 are not exposed by the assembler (use `.word 0x65xx` etc. if ever needed).

### 3.8 IRQ - raise an engine interrupt

```
IRQ   0111 xxx w xxxxxxnn     nn = engine IRQ number 0..3, w = wait for the host to clear it
```
`IRQ n` or `IRQ n, WAIT`. Cycles: 1 (+ wait when `WAIT`). Engine IRQ 0..3 are bits 1..4 of
the IRQ aggregator. `IRQ n, WAIT` behaves like `IRQ n` followed by `WAIT IRQCLR n` (the spec only says "waits until the host
clears it"; the exact cycle behaviour is defined by the step decoder).

### 3.9 CTL - control strobes

```
CTL   1000 xxxx bbbbbbbb
```

| Flag | Bits set | Effect |
|---|---|---|
| `CRCINIT0` | bit0 | load CRC profile 0 initial value |
| `CRCINIT1` | bits 0 and 1 | load CRC profile 1 initial value (bit1 = `crc_sel`) |
| `CODERST` | bit2 | reset NRZI level / stuff counter |
| `CLRERR` | bit3 | clear sticky RXERR / ARB / TMO / EOP flags |
| `AUTORX_ON` | bit4 | set `LINE.auto_rx` |
| `AUTORX_OFF` | bit5 | clear `LINE.auto_rx` |
| `RXFLUSH` | bit6 | flush the Rx framer / discard partial word |
| `ABORT` | bit7 | abort Tx and Rx framers |

The CRC unit receives the `CRCINIT` strobe one clock after the `CTL` cycle: the register holds the new
initial value from the second cycle after `CTL`, so a `JMP CRCBAD` in the very next instruction still sees
the previous result. `XF` with `CRC` (C=1) feeds its data bits to the CRC for T=1 (sent bits), T=0,R=0
(the all-ones clock-only frame) and R=1 (received bits); see the architecture spec §7.

Flags are separated by commas or spaces and OR-ed together; a plain number 0..255 (or a constant
expression, e.g. `CTL 0x10 | 0x20`) is also accepted as a raw bit mask. Cycles: 1. Example: `CTL CRCINIT1, CLRERR` = 0x800B.

### 3.10 CALL

```
CALL  1001 xxxx aaaaaaaa      LR <- PC+1, PC <- addr (0..255, < PM depth)
```
Cycles: 1. There is a single link register: no nested calls without saving `LR` (no stack).

## 4. Errors reported

| Situation | Message (abridged) |
|---|---|
| unknown mnemonic or directive | `unknown mnemonic 'FROB'` |
| undefined symbol | `undefined symbol 'name'` |
| duplicate label / `.equ` | `duplicate label/symbol 'x' (first defined at line N)` |
| immediate / count / mask out of range | `LD immediate 300 out of range 0..255` |
| jump or call target outside memory | `JMP target 130 out of range 0..127 (program memory depth 128)` |
| program too big / `.org` out of range | `program does not fit: address 128 >= program memory depth 128` |
| bad operand, unknown flag/condition/option, extra operands | message names the offending item |

## 5. Loading a program into the chip (testbenches)

Program memory is host-writable: word *n* lives at Wishbone word address `0x100 + n`
(`PM_BASE = 0x100`). The program is written while the engine is halted (`SUP_CTRL.RUN = 0`), then
`SUP_START_PC` is set and `GEN`/`RUN` are written.

**Method A: from the `.hex` file.**

```verilog
reg [15:0] prog [0:127];
integer i;
initial $readmemh("uart_tx.hex", prog);    // assembled with --words 128
...
for (i = 0; i < 128; i = i + 1)
    wb_write(10'h100 + i, prog[i]);
wb_write(10'h002, 0);          // SUP_START_PC
wb_write(10'h000, 16'h0003);   // GEN=1, RUN=1
```

**Method B: from the `--verilog` include.** Declare `reg [15:0] pm_word [0:127];`, then inside
a task or `initial` block write ``include "uart_tx.vh"`` (this expands to the
`pm_word[i] = 16'h...;` assignments) and write the array out as in method A.

**Method C: preloaded memory.** For simulation or FPGA builds the top-level parameter
`PM_INIT = "uart_tx.hex"` makes `prog_mem` `$readmemh` the image at time zero (use `--words 128`
so every word is defined).

Assembling from a testbench flow (path to the interpreter as in the project runner):

```
python -I tools/peasm.py firmware/uart_tx.pasm \
       -o firmware/uart_tx.hex --words 128 -l build/uart_tx.lst
```

## 6. Examples

The examples are illustrations of how the instructions combine. They assume that the host has
already configured FMT/TIM/LINE/CRC profiles and the pin mux for the protocol (section 5 of the
architecture spec gives the settings); exact line sequencing depends on those profiles. Every
block below is assembled by `test_peasm.py`, so the syntax is always current.

### 6.1 UART transmit loop (8N1, bytes from the TX FIFO)

```pasm
        .equ NBYTES 16
            LD   X, NBYTES-1        ; X counts down 15 .. 0 -> 16 frames
    next:   XF   TX=FIFO            ; waits for a Tx slot and a non-empty FIFO
            JMP  XDEC, next         ; X != 0 ? loop, then X <- X-1
            WAIT TXIDLE             ; last stop bit fully out
            IRQ  0                  ; tell the host
            HALT
```
Frames are queued back to back through the one-deep slot, so the line shows no gap between
bytes. Cycle count is dominated by the frame time (spec 5: `R x CELL x (start + data + stop)` clocks).

### 6.2 SPI burst (mode 0, 4 bytes full duplex, CS framed)

```pasm
        .equ N 4
            SET  CLK=0, DAT=0, CS=0     ; drive idle levels; CS (L3 lvl 0) = inactive
            SET  CS=1                   ; L3 asserted -> CS arbiter activates the target
            WAIT CELLS 1                ; CS set-up time
            LD   X, N-1
    byte:   XF   TX=FIFO, RX=FIFO       ; shift one byte out and one in, in lockstep
            JMP  XDEC, byte
            WAIT TXIDLE
            WAIT CELLS 1                ; CS hold time
            SET  CS=0                   ; deassert
            IRQ  0
            HALT
```

### 6.3 I2C write with START, ACK check and STOP

```pasm
        .equ ADDRW  0xA0            ; 7-bit address 0x50, R/W = 0
        .equ NBYTES 3
            SET  DAT=Z, CLK=Z       ; bus idle, both lines released (open drain)
            WAIT CELLS 4
            SET  DAT=0              ; START: SDA falls while SCL is high
            WAIT CELLS 2
            SET  CLK=0              ; take SCL low; the framer toggles it from here
            LD   X, ADDRW
            XF   TX=X N=8           ; address byte
            XF   RX=X N=1           ; 9th cell: slave drives ACK (0); result -> X
            JMP  XNZ, nack
            LD   Y, NBYTES-1
    data:   XF   TX=FIFO N=8
            XF   RX=X N=1
            JMP  XNZ, nack
            JMP  YDEC, data
    stop:   SET  DAT=0              ; SDA low while SCL low
            SET  CLK=Z              ; release SCL
            WAIT CELLS 2
            SET  DAT=Z              ; STOP: SDA rises while SCL is high
            IRQ  0
            HALT
    nack:   CTL  CLRERR
            IRQ  1                  ; host sees the NACK
            JMP  stop
```
With `arb_en`, an `XF` that loses arbitration aborts the frame and sets the ARB flag; add
`JMP ARB, lost` after each `XF` to give up the bus.

### 6.4 USB low-speed packet: SYNC + PID + data + CRC16 + EOP (sketch)

```pasm
        .equ SYNC  0x80             ; KJKJKJKK after NRZI (LSB first)
        .equ PID_D0 0xC3            ; DATA0
        .equ NDATA 2
            SET  DAT=1, AUX=0       ; J state, drive
            CTL  CODERST            ; NRZI level and stuff counter to idle
            LD   X, SYNC
            XF   TX=X N=8
            LD   X, PID_D0
            XF   TX=X N=8
            CTL  CRCINIT0           ; CRC16 starts after the PID
            LD   Y, NDATA-1
    dloop:  XF   TX=FIFO CRC N=8    ; data bits feed the CRC unit
            JMP  YDEC, dloop
            XF   TX=CRC             ; CRC (xor-out applied) as 16 bit frame
            WAIT TXIDLE
            SET  DAT=0, AUX=0       ; SE0
            WAIT CELLS 2            ; two bit times of SE0
            SET  DAT=1, AUX=0       ; J
            WAIT CELLS 1
            SET  DAT=Z, AUX=Z       ; release the bus
            IRQ  0
            HALT
```
Bit stuffing and NRZI are done by the Tx framer from the LINE profile. Receive-side programs use
`XF RX=FIFO` with the async/packet profile and test `JMP EOP`, `JMP CRCBAD` and `JMP TMO`.

## 7. Listing example

```
000  5003      LD X, 3
001  3800  next: XF TX=FIFO
002  4301      JMP XDEC, next
003  F000      HALT
```
(Address, hex word, source.) For a label-only line only the address column is printed.

## 8. Design notes and limitations

* One pass collects labels, `.equ` and `.org`; a second pass encodes, so labels can be used
  before they are defined in `JMP`, `CALL` and `.word`.
* No macros, includes or relocation; programs are always placed at address 0 (the supervisor's
  `SUP_START_PC` can point elsewhere).
* Range checking follows the encodings: 8-bit immediates, 4-bit masks, 8-bit jump addresses (so at
  most 256 words are addressable even with `--depth 512`).
* The tool does not model run-time behaviour; whether an `XF` sequence matches the programmed
  profile is checked by the system testbenches.
