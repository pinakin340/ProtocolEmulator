# Protocol Emulator ASIC: architecture specification

| | |
|---|---|
| Document | PE-ARCH-001 |
| Revision | 2.1 (2026-12-16), change log in section 16 |
| Status | Baseline for the Tiny Tapeout chip. Sections 1-16 describe the engine block, section 17 the chip around it |
| Supersedes | "Architecture Description" (7 Nov 2026) connection tables (now filled in) |

This is the normative specification. RTL, testbenches and the datasheet must agree with it.
Where the RTL and this document disagree, the document is wrong only if it is changed first.

---

## 1. Concept

The chip is a **programmable protocol engine**, not a set of fixed UART/SPI/I2C blocks.
The engine works in three layers. Each layer covers only what the layer below cannot
do at speed:

<!-- pdf: figures/three_layers.svg | The three layers -->
```
 firmware (Protocol Program Memory, 16-bit steps)      ← which frames, in what order, decisions
 ───────────────────────────────────────────────────────
 framers (Tx/Rx Framer, CRC unit)                       ← bit-cell timing, coding, parity, CRC
 ───────────────────────────────────────────────────────
 pins (Pin Mux, Clk_out / CS arbiters, synchronizers)   ← which pad, push-pull/open-drain, invert
```

* A **bit cell** is the unit of time on a line. A cell is `CELL` BRG ticks long (1–32).
  Within a cell, four programmable tick positions place the data change, the clock-active
  edge, the clock-idle edge and the sample point. All four protocols, and the SPI
  modes, are different settings of these positions (§5).
* A **frame** is up to 16 data bits with optional start bit, parity, stop bits, NRZI, bit
  stuffing and CRC accumulation.
* A **program** sequences frames and line states (`SET`/`WAIT` build START/STOP/EOP and
  other non-data sequences) and makes decisions (`JMP` on ACK, error, CRC, EOP, timeout).

Design rules (from the design doc "General Design Considerations" and Roadmap Stage 5):
1. **One clock domain.** Every flop uses `clk` rising edges (the optional BRG `X16_PIN` debug
   waveform is the only exception). BRG waveforms are placeholders for pins only. Logic uses
   the one-cycle strobes `x16_tick` ("tick").
2. **Every module is parametric on `BUS_W`** (default 16, minimum 16 at system level).
3. Asynchronous active-low reset with synchronous de-assertion (System Supervisor).
4. No latches, no combinational loops, no internally generated clocks.

## 2. Block diagram

![Figure - Top-level block diagram](figures/system_block_diagram.svg)

<!-- pdf: skip -->
```
                     ┌──────────────────────────────────────────────────────────────────────┐
  Wishbone B4  ─────►│ (12) WB Bus Decoder ──reg bus──┬───────┬───────┬───────┬──────┬──────┤
  (host CPU)         │                               SUP     IRQ     BRG     CFG    PIN   BUF   PM
  irq ◄──────────────│ (3) Interrupt Aggregator ◄── error / event pulses from all blocks       │
                     │        │ status                                                       │
                     │        ▼                                                              │
                     │ (2) System Supervisor ── run/halt/step, soft reset, flush, abort ─┐   │
                     │                                                                   ▼   │
                     │ (4) Protocol Program Memory ──instr──► (5) Protocol Step Decoder      │
                     │                                         (engine: PC, X, Y, LR)       │
                     │ (6) Protocol Config Reg File ─fmt/tim/line/crc─┐   │ XF / SET / CTL    │
                     │                                                ▼   ▼                   │
  ┌──────────┐ tick  │ (1) Baud Rate Gen ──x16_tick──► (7) Tx Framer ──samp_strobe──► (8) Rx Framer
  │          │──────►│        │ baud_clk/sclk/x16       │  line_lvl/oe[3:0]            │ word
  └──────────┘       │        ▼                         ▼                              ▼
                     │ (9) Clk_out Arbiter ◄── CLK line  │ DAT AUX                  Message Buffer
                     │ (10) CS Arbiter ◄────── CS line   │                         (TX | RX split)
                     │        │ cs[6:0]                  │        CRC unit ◄── tx/rx bits
                     │        ▼                          ▼                              │
                     │ (11) Pin Mux: pad_out/pad_oe/pad_in, open-drain, invert, 2-FF sync ─► dat_in/aux_in/clk_in
                     └───────────────────────────────┬──────────────────────────────────────┘
                                                     ▼
                                              pads[N_PADS-1:0]
```

## 3. Top level: `protocol_emulator_top`

### 3.1 Parameters

| Name | Default | Description |
|---|---|---|
| `BUS_W` | 16 | Host data bus and register width (≥ 16) |
| `ADR_W` | 10 | Wishbone word-address width |
| `PM_AW` | 7 | Program memory address bits (`PM_DEPTH = 2**PM_AW` = 128 words) |
| `BUF_AW` | 4 | Message buffer address bits (`BUF_DEPTH` = 16 words) |
| `N_PADS` | 12 | Number of bidirectional pads (**≤ 12**: the pad register map of §9 holds PAD0–PAD11; `pin_mux` has a simulation-only check) |
| `N_CS` | 7 | Chip-select outputs |
| `PM_INIT` | `""` | Optional `$readmemh` file for program memory (FPGA builds / simulation) |
| `X16_PIN` | 0 | Passed to the BRG |

### 3.2 Ports

| Port | Dir | Width | Description |
|---|---|---|---|
| `clk` | in | 1 | System clock (60 MHz on the chip, section 17; 100 MHz was the FPGA target) |
| `rst_n` | in | 1 | Asynchronous active-low reset (synchronized inside) |
| `wb_cyc_i, wb_stb_i, wb_we_i` | in | 1 | Wishbone B4 classic |
| `wb_adr_i` | in | ADR_W | Word address |
| `wb_dat_i` | in | BUS_W | Write data |
| `wb_dat_o` | out | BUS_W | Read data (valid with ack) |
| `wb_ack_o` | out | 1 | One wait state per access |
| `irq` | out | 1 | Level interrupt: OR of enabled pending sources |
| `pad_out, pad_oe` | out | N_PADS | Pad output value / output enable |
| `pad_in` | in | N_PADS | Pad input (asynchronous) |
| `rst_n_sync_o` | out | 1 | Synchronized reset, for logic around the block (the SPI bridge) |
| `eng_running_o`, `eng_fault_o` | out | 1 | Same as `SUP_STATUS` running and fault |

## 4. Host address map (word addresses)

| Range | Block | Offsets |
|---|---|---|
| 0x000–0x00F | System Supervisor | §8.2 |
| 0x010–0x01F | Interrupt Aggregator | §8.3 |
| 0x020–0x02F | Baud Rate Generator | 0x0 BRGr (`wr_baud/rd_baud`), 0x1 CTRL (`wr_ctrl/rd_ctrl`) |
| 0x030–0x04F | Protocol Config Reg File | §6 |
| 0x050–0x05F | Pin Mux / CS / Clk_out | §9 |
| 0x060–0x06F | Message Buffer | §10 |
| 0x100 – (0x100 + `PM_DEPTH` − 1) | Program Memory | word *n* at 0x100+*n*; default `PM_AW` = 7 gives **0x100–0x17F** (128 words). Reads above the window return 0, writes are ignored, there is no aliasing |
| other | — | reads 0, writes ignored, always acked |

Every slave sees the same internal **register bus**:
`reg_sel` (1-cycle strobe for this slave), `reg_we`, `reg_addr[7:0]` (offset within the
slave), `reg_wdata[BUS_W-1:0]`, and returns `reg_rdata[BUS_W-1:0]` **combinationally**.
Read side effects (RX pop, W1C) happen only on `reg_sel & ~reg_we` / `reg_sel & reg_we`.

## 5. Bit-cell timing model

![Figure - The four events inside one bit](figures/bit_cell_timing.svg)

![Figure - The same bit for four protocols](figures/bit_cell_protocols.svg)

`tick` = BRG `x16_tick` (one `clk` cycle every R = 2·BRGr+1 cycles; every cycle if BRGr = 0).
**The BRG only produces ticks while `CTRL.EN` = 1** (reset state EN = 0): with EN = 0 neither the
framers nor `WAIT TICKS/CELLS` advance. BRGr, CPOL, CPHA and BRGH are latched while EN = 0 and take
effect on the next enable, so a program or its host setup must write BRGr first and then set EN.

```
bit time  = R × CELL clocks,   CELL = cell_len_m1 + 1   (1 … 32 ticks)
bit rate  = Fclk / (R × CELL)
```

Within a cell the **phase** k runs 0 … CELL-1, one value per tick. A Tx frame begins at the
first tick after it is accepted (that tick is phase 0 of the first cell).

| Position | Meaning |
|---|---|
| `dout_t` | Phase at which the data line takes the new cell's value |
| `cka_t` | Phase at which CLK goes to its **active** level (`~ck_base`) |
| `cki_t` | Phase at which CLK returns to `ck_base`. **0 = at the end of the cell** |
| `samp_t` | Phase at which the input is sampled (Rx) / `samp_strobe` fires (sync) |

CLK level at phase k (when `ck_en`): `active = (k >= cka_t) && (cki_t == 0 || k < cki_t)`.
After the last cell of a frame the CLK returns to `ck_base`.

**Protocol settings at CELL = 16:**

| Protocol | dout_t | cka_t | cki_t | samp_t | ck_base | ck_en | Notes |
|---|---|---|---|---|---|---|---|
| UART | 0 | – | – | 8 | – | 0 | rx async, majority 7/8/9 |
| SPI mode 0 (CPOL0 CPHA0) | 0 | 8 | 0 | 8 | 0 | 1 | |
| SPI mode 1 (CPOL0 CPHA1) | 0 | 0 | 8 | 8 | 0 | 1 | data change on leading edge |
| SPI mode 2 (CPOL1 CPHA0) | 0 | 8 | 0 | 8 | 1 | 1 | |
| SPI mode 3 (CPOL1 CPHA1) | 0 | 0 | 8 | 8 | 1 | 1 | |
| I2C | 4 | 8 | 0 | 12 | 0 | 1 | open-drain, stretch_en, arb_en |
| USB-LS (CELL = 6) | 0 | – | – | 3 | – | 0 | NRZI, stuff 6, diff, SE0, resync |

**Clock stretching (`stretch_en`).** While CLK is released (level 1) and `clk_in` reads 0,
ticks are ignored, so the high phase is counted from the moment SCL is actually high. This adds
a ≥ 3-cycle synchronizer delay to every high phase.

**Synchronizer latency.** Pad inputs pass 2 flops. A pad change is visible to logic 2–3
`clk` cycles later.

## 6. Protocol Configuration Reg File (block 6, base 0x030)

| Off | Name | Bits | Reset |
|---|---|---|---|
| 0x00 | FMT0 | [3:0] nbits_m1 · [4] lsb_first · [6:5] parity (0 none, 1 even, 2 odd) · [8:7] stop_bits (0–2) · [9] start_bit_en · [10] rx_async · [11] rx_pkt | 0x0017 (8 bits, LSB first) |
| 0x01 | FMT1 | same as FMT0 (FMT1 is also the **auto-RX** profile, see below) | 0x0017 |
| 0x02 | TIM0 | [4:0] cell_len_m1 · [9:5] dout_t · [14:10] samp_t | 0x200F (CELL 16, samp 8) |
| 0x03 | TIM1 | [4:0] cka_t · [9:5] cki_t · [10] ck_base · [11] ck_en · [12] stretch_en | 0x0008 |
| 0x04 | LINE | [0] nrzi_en · [3:1] stuff_n · [4] diff_en · [5] se0_en · [6] arb_en · [7] maj_en · [8] resync_en · [9] rx_idle_lvl · [10] auto_rx | 0x0200 |
| 0x05 | CRC0_CFG | [3:0] width_m1 · [4] reflect | 0x001F |
| 0x06 | CRC0_POLY | polynomial, normal form, without x^W | 0x8005 |
| 0x07 | CRC0_INIT | initial register value | 0xFFFF |
| 0x08 | CRC0_XOR | XOR applied to the transmitted CRC | 0xFFFF |
| 0x09 | CRC0_RES | expected register residue after data + CRC | 0xB001 |
| 0x0A | ADR | Address register (AdReg), `XF` source | 0 |
| 0x0B | RX_TMO | Rx hunt timeout in ticks, 0 = none | 0 |
| 0x0C | CRC1_CFG | as CRC0 | 0x0014 (CRC5) |
| 0x0D | CRC1_POLY | | 0x0005 |
| 0x0E | CRC1_INIT | | 0x001F |
| 0x0F | CRC1_XOR | | 0x001F |
| 0x10 | CRC1_RES | | 0x0006 |
| 0x11 | CRC_VAL | RO: current CRC register | – |

Reset values are the USB CRC16 (CRC0) and CRC5 (CRC1) profiles. `LINE.auto_rx` can also be
set and cleared by the engine (`CTL`). An engine pulse wins over a host write in the same
cycle.

**FMT field notes (accepted interpretations).**
* `stop_bits` = 3 is reserved and behaves as 2 on every path (XF frames and auto-RX).
* `parity` = 3 is treated as odd.
* `start_bit_en` applies to Tx frames and to the synchronous/packet cases only: an **asynchronous
  frame Rx (UART style) always has a start cell** (the start edge), `start_bit_en` is ignored there.
* `rx_pkt` selects the packet receiver (USB style) for asynchronous XF receives; the auto-RX path
  uses FMT1.`rx_pkt` as well, but a packet-mode auto frame is never re-armed (see below).
* `CRCn_CFG` width_m1 up to 15 (width 16), `RES` is compared masked to the width.

**Auto-RX (`LINE.auto_rx`, or CTL `AUTORX_ON/OFF`).** The Rx framer arms itself whenever idle, with
the **FMT1** profile (nbits, order, parity, stop, `rx_pkt`), asynchronous mode forced and
`crc_en` = 0 (Rx CRC accumulation is not available in auto-RX). Each received word is pushed into the
RX region by the framer itself (`word_auto`); an engine `XF` receive is independent of it. A
packet-mode (`rx_pkt` = 1) auto arm is not re-armed. Clearing `auto_rx` cancels an auto arm that is
still hunting (busy drops, no done); a frame already in progress completes and its word is still
pushed. Auto-RX and an engine push (`MOV PUSH`, `XF` dd = 0) share the one RX write port: if both
want to push in the same cycle the engine word wins, the auto word is lost and **RX_OVERRUN is
raised** (firmware should avoid pushing to the RX FIFO while auto-RX is on). The RX timeout
`RX_TMO` counts hunting ticks of the current arm only.

## 7. Protocol Step Decoder (block 5): ISA

16-bit instructions, one per `clk` cycle unless stalled. Program memory reads are
combinational. Registers: `PC[PM_AW-1:0]`, `X`, `Y` (BUS_W), `LR` (PM_AW).
Sticky flags: `RXERR` (parity | framing | stuff | overrun), `ARB`, `TMO`, `EOP`.

| Op | Mnemonic | Encoding `[15:12] [11:0]` | Cycles |
|---|---|---|---|
| 0 | `NOP` | `0000 xxxx xxxx xxxx` | 1 |
| 1 | `SET mask, lvl, oe` | `0001 mmmm llll oooo`. For each logical line i in mask: lvl[i], oe[i] | 1 |
| 2 | `WAIT src, pol, arg` | `0010 sss p aaaaaaaa` | 1 + wait |
| 3 | `XF` | `0011 T R ss dd P C nnnn` | 1 + stall |
| 4 | `JMP cond, addr` | `0100 cccc aaaaaaaa` | 1 |
| 5 | `LD reg, imm8` | `0101 xxx r iiiiiiii`. r=0 X, r=1 Y (zero-extended) | 1 |
| 6 | `MOV fn` | `0110 ffff xxxxxxxx`. 0 PULL X (TX FIFO → X, stalls if empty) · 1 PUSH X (X → RX FIFO, stalls if full) · 2 X←Y · 3 Y←X · 4 X←ADR | 1 + stall |
| 7 | `IRQ n [,wait]` | `0111 xxx w xxxxxxnn`. Set engine IRQ n; w=1 waits until the host clears it | 1 (+ wait) |
| 8 | `CTL bits` | `1000 xxxx bbbbbbbb`. [0] crc_init · [1] crc_sel (profile for crc_init) · [2] coding_reset · [3] clr_err · [4] auto_rx_on · [5] auto_rx_off · [6] rx_flush · [7] abort framers | 1 |
| 9 | `CALL addr` | `1001 xxxx aaaaaaaa`. LR ← PC+1 | 1 |
| A | `RET` | `1010 xxxx xxxxxxxx`. PC ← LR | 1 |
| F | `HALT` | `1111 xxxx xxxxxxxx`. Stop, raise ENG_HALT IRQ | 1 |
| B–E | illegal | → fault, halt, ENG_FAULT IRQ | – |

**Logical lines** (SET mask/lvl/oe bit order): L0 = DAT, L1 = AUX, L2 = CLK, L3 = CS.
Reset and soft reset: oe = 0 (released), lvl = 1 for DAT, AUX and CLK, lvl = 0 (not selected) for CS. The first
`SET` that turns the CS driver on therefore changes only `oe`, and the pad shows no short select pulse.

**WAIT sources** (`sss`): 0 TICKS arg · 1 CELLS arg (arg × CELL ticks) · 2 PIN: pad arg[3:0]
== pol · 3 TXNE (TX FIFO not empty) · 4 TXIDLE (Tx framer idle, nothing queued) · 5 IRQCLR
arg[1:0] (host cleared engine IRQ n) · 6 CYCLES arg · 7 RXIDLE. An arg of 0 for
TICKS/CELLS/CYCLES completes in 1 cycle.

**XF (transfer frame)**: `T`=[11] tx_en, `R`=[10] rx_en, `ss`=[9:8] tx source (0 TX FIFO,
1 X, 2 ADR, 3 CRC), `dd`=[7:6] rx destination (0 RX FIFO, 1 X, 2/3 discard), `P`=[5]
profile (FMT0/FMT1), `C`=[4] crc_en, `nnnn`=[3:0] bit count (0 = profile nbits, else 1–15).

| Case | Behaviour |
|---|---|
| T=1, R=0 | Waits for a free Tx slot (and a non-empty TX FIFO if ss=0), then hands the frame to the Tx framer and retires. Frames queue back-to-back with **no gap** (one-deep slot). |
| T=0, R=0 | (sync clock-only frame) sends all-ones data |
| R=1, profile sync | Waits until the Tx framer is idle, starts a Tx frame (data = source if T=1, else all ones) and arms Rx in lockstep, then stalls until the Rx word is complete. Routes the word to dd. |
| R=1, profile async | Arms the Rx framer (T ignored), stalls until frame / packet word / EOP / timeout, and routes the word to dd. Clears EOP at arm. |
| ss=3 (CRC) | Data = current CRC ⊕ XOR of the selected profile, bits = profile width, order = LSB first if reflect. Captured when the frame **starts**, so queued data frames are included. No start/parity/stop. |
| C=1 | Each data bit (before stuffing/NRZI) of this frame feeds the CRC unit. This holds for T=1 (the transmitted bits), for T=0,R=0 (the all-ones clock-only frame feeds ones), and for R=1 (the received bits). For a sync R=1 frame with T=1 the transmitted bits are fed, not the received ones (no double counting). It is ignored for ss=3 (the CRC frame itself never feeds the CRC) |

**JMP conditions** (`cccc`): 0 always · 1 X==0 · 2 X!=0 · 3 X--!=0 (test, then X−1) ·
4 Y--!=0 · 5 X==Y · 6 X!=Y · 7 DAT_IN==1 · 8 DAT_IN==0 · 9 TX FIFO empty · 10 TX FIFO not
empty · 11 RXERR · 12 CRC bad (CRC ≠ residue) · 13 ARB lost · 14 TIMEOUT · 15 EOP.

**Run control:** the host writes `SUP_CTRL.RUN=1`, which loads PC ← START_PC and runs.
`RUN=0`, a halt-policy hit or `HALT` stops the engine. `STEP` (while halted) runs until one
instruction retires. A halt aborts any stall immediately.

**Accepted engine behaviours (normative refinements; the `step_decoder` header holds the full list).**
1. *Cycle counts.* A non-stalling instruction takes 1 cycle. `WAIT TICKS n` counts ticks from the
   cycle **after** issue (a tick in the issue cycle is not counted) and retires in the cycle of the
   n-th tick; `WAIT CELLS n` counts n × (CELL) ticks the same way, with the cell length latched at
   issue; `WAIT CYCLES n` retires in cycle n+1. n = 0 retires in 1 cycle. Level waits (PIN, TXNE,
   TXIDLE, IRQCLR, RXIDLE) retire in the first cycle in which the condition is true, the issue cycle
   included (so `WAIT IRQCLR` on an already clear IRQ retires at once). `WAIT PIN` with an index
   ≥ N_PADS reads 1.
2. *MOV.* Function codes 5–15 are reserved and execute as NOP. Only opcodes B–E are illegal.
3. *HALT / fault / step.* `HALT` retires (PC advances to the next word) and then halts. An illegal
   opcode leaves PC on the offending word, sets `SUP_STATUS.fault` until the next run start (or
   reset) and halts. A single step that finishes does not raise ENG_HALT (only the `HALT`
   instruction does).
4. *Sticky flags* (RXERR, ARB, TMO, EOP) are captured at all times, also while halted. They are
   cleared by reset, soft reset, run start and `CTL clr_err`; EOP is also cleared at each
   asynchronous Rx arm. An event in the same cycle as a clear wins.
5. *Registers.* X, Y, LR and `crc_sel` survive a run start (so X/Y can be preloaded) and are cleared
   by reset and soft reset. Host X/Y writes (SUP_X/SUP_Y) are ignored while the engine runs; they
   are honoured while it is halted **and while `GEN` = 0 holds it in soft reset**. Soft reset clears
   X/Y once, in its first cycle, so a write made while `GEN` = 0 is kept when `GEN` is set.
6. *JMP/CALL address* is 8 bits, truncated to `PM_AW` bits. `JMP X--/Y--` test the old value and
   always decrement (wrapping).
7. *CTL crc_init.* `CTL` bit 0 loads the initial value of the profile selected by bit 1. The
   `crc_init` strobe reaches the CRC unit one `clk` after the `CTL` cycle, so the register holds the
   new initial value from the second cycle after `CTL` (a `JMP CRCBAD` in the very next cycle still
   sees the previous result). `CTL` without bit 0 never changes the selected profile.
8. *Sync XF with arbitration loss.* If `arb_lost` is seen while a synchronous R=1 `XF` waits, the
   framers are aborted and the instruction retires. For async R=1 the word is routed when
   `rx_word_valid` is seen; CRC_ERR is raised when an arm with C=1 ends at EOP with a bad CRC.
9. *XF T=0* frames are listen-only: `no_arb` is set, so the Tx framer never raises ARB_LOST for them
   (I2C ACK and read data bits). `T=1` frames still arbitrate when `LINE.arb_en` = 1.

## 8. Control blocks

### 8.1 Baud Rate Generator (block 1, `baud_rate_gen` V4)

![Figure - Baud rate generator](figures/brg_circuit.svg)

As specified in the design doc table: `x16_tick`, `baud_tick`, `sample_en`, `shift_en`, `sclk`,
`baud_clk(_n)`, `clk_x16(_n)`, CTRL bits EN/CPOL/CPHA/x16oe/baudoe/sclkoe/BRGH. At system level
only **`x16_tick`** times the framers. The waveforms feed the Clk_out Arbiter.
V4 has split data ports: `bus_in` (write data), `bus_out` (read data, 0 when idle) and `bus_oe` (a read is
being served). Registers, priorities and timing are those of V3. The chip has no internal tri-state net.

### 8.2 System Supervisor (block 2, base 0x000)

| Off | Name | Description |
|---|---|---|
| 0x0 | SUP_CTRL | [0] GEN (0 = engine, framers, CRC, buffer held in soft reset; reset 0) · [1] RUN (R: running; W1 start, W0 halt) · [2] STEP (W1) · [3] FLUSH_TX (W1) · [4] FLUSH_RX (W1) · [5] ABORT (W1) |
| 0x1 | SUP_STATUS | RO [0] running · [1] halted · [2] stalled · [3] tx_busy · [4] rx_busy · [5] fault · [15:8] PC |
| 0x2 | SUP_START_PC | engine start address |
| 0x3 | SUP_HALT_MASK | IRQ sources that halt the engine and abort the framers ("decide") |
| 0x4 | SUP_ID | RO 0x5045 ("PE") |
| 0x5 | SUP_X | engine X (written only while halted or while `GEN` = 0; ignored while running) |
| 0x6 | SUP_Y | engine Y (same rule as SUP_X) |

It also does reset synchronization (2-flop, async assert / sync de-assert). Writing
FLUSH_TX and FLUSH_RX together re-applies BUF_SPLIT (also while `GEN` = 0, so the host can program
the split before setting `GEN`).

**SUP_CTRL / SUP_STATUS semantics (accepted interpretation).**
* Every `SUP_CTRL` write stores `GEN` ← wdata[0]. Software must keep bit 0 set when it writes
  RUN/STEP/FLUSH/ABORT; a write with bit 0 clear puts engine, framers, CRC unit and buffer back into
  soft reset. `RUN` = 1 while the engine is not running requests a start; `RUN` = 0 while running
  halts it. STEP, FLUSH_TX, FLUSH_RX and ABORT are write-1 pulses.
* `SUP_CTRL` reads back [0] `GEN`, [1] engine running. `SUP_STATUS` [1] halted = ~running, so it also
  reads 1 while `GEN` = 0 (soft reset); [15:8] PC is truncated to 8 bits.
* All control pulses (run start, halt, step, flush, abort, X/Y write) are registered: they reach the
  engine one cycle after the register write, and last one cycle.
* Halt policy: the condition `engine running & |(IRQ_STATUS & SUP_HALT_MASK)` is edge detected; it
  halts the engine and aborts the framers once, and re-arms only after the condition has been false
  for at least one cycle. It uses the sticky `IRQ_STATUS` (not masked by `IRQ_ENABLE`).
* `SUP_START_PC` keeps `PM_AW` bits, `SUP_HALT_MASK` keeps 16 bits.

### 8.3 Interrupt Aggregator (block 3, base 0x010)

| Off | Name | Description |
|---|---|---|
| 0x0 | IRQ_STATUS | sticky, set by source pulses, **write-1-to-clear** |
| 0x1 | IRQ_ENABLE | mask (reset 0) |
| 0x2 | IRQ_ID | RO [3:0] lowest pending enabled source, [15] valid |
| 0x3 | IRQ_PEND | RO status & enable |

| Bit | Source | Bit | Source |
|---|---|---|---|
| 0 | ENG_HALT | 8 | PARITY_ERR |
| 1–4 | ENG_IRQ0–3 | 9 | FRAME_ERR |
| 5 | TX_EMPTY (became empty) | 10 | STUFF_ERR |
| 6 | RX_AVAIL (became non-empty) | 11 | CRC_ERR (rx packet ended at EOP with bad CRC) |
| 7 | RX_OVERRUN | 12 | ARB_LOST |
| 13 | TIMEOUT | 14 | ENG_FAULT |
| 15 | TX_OVERFLOW (host push to full TX) | | |

`irq = |(IRQ_STATUS & IRQ_ENABLE)`. Priority: lowest bit number wins. A source pulse in the same
cycle as a W1C of its bit **wins** (the bit stays set). An event in cycle n is visible in
`IRQ_STATUS` after edge n and on `irq` in cycle n+1.

## 9. Pin layer (blocks 9, 10, 11, base 0x050)

| Off | Name | Description |
|---|---|---|
| 0x0–0xB | PAD0–PAD11 | [3:0] fsel · [4] open_drain · [5] invert. Reset 0 (Hi-Z) |
| 0xC | IN_SEL | [3:0] dat_in pad · [7:4] aux_in pad · [11:8] clk_in pad (≥ N_PADS → reads 1). Reset 0xFFF |
| 0xD | CLK_SRC | [2:0] 0 framer CLK line · 1 baud_clk · 2 baud_clk_n · 3 sclk · 4 clk_x16 · 5 clk_x16_n · 6 const 0 · 7 const 1 |
| 0xE | CS_CFG | [2:0] target · [3] active_high · [4] use_x (target = X[2:0]) |
| 0xF | PAD_IN | RO synchronized pad inputs (raw, **not** inverted; bits ≥ N_PADS read 0). `dat_in/aux_in/clk_in` do apply the per-pad invert |

**fsel:** 0 Hi-Z · 1 DAT · 2 AUX · 3 CLK (after Clk_out Arbiter) · 4–10 CS0–CS6 · 11 drive 0 ·
12 drive 1 · 13–15 Hi-Z.

**Pad drive:** `v = lvl ^ invert`. Push-pull: `pad_out = v`, `pad_oe = oe`.
Open-drain: `pad_out = 0`, `pad_oe = oe & ~v` (drives only low; 1 = released).
Inputs: every pad passes a 2-flop synchronizer (reset value 1), and the invert bit applies.
`pad_out` and `pad_oe` are combinational. If one `SET` changes the level and the output enable of a line together, the pad may
show the old level for a moment. Firmware sets the level first (oe = 0) and drives in the next instruction where that matters. CS needs no such step, see the reset values in section 7.

**Output enable of the CLK pad.** `CLK_SRC` selects only the *level* of the CLK line. The output
enable always comes from the engine's `SET` of logical line L2 (framer `line_oe[2]`), whichever
source is selected: for `CLK_SRC` 1–7 firmware must still execute `SET CLK, oe = 1` (and the BRG's own
output-enable bits for the BRG waveforms) before anything appears on the pad.

**CS Arbiter:** while the engine's CS line L3 is asserted (lvl = 1), the target output is active
and all others inactive. CS outputs are driven while L3.oe = 1.

## 10. Message Buffer (RegBuf + RegBufSpl, base 0x060)

One array of `BUF_DEPTH` words, statically split into a TX region [0, SPLIT) and an RX region
[SPLIT, DEPTH). Each region is a circular FIFO.

| Off | Name | Description |
|---|---|---|
| 0x0 | BUF_TXDATA | W: push to TX region (full → dropped + TX_OVERFLOW) |
| 0x1 | BUF_RXDATA | R: pop RX head (empty → reads 0) |
| 0x2 | BUF_STATUS | RO [4:0] tx_count · [9:5] rx_count · [10] tx_full · [11] tx_empty · [12] rx_full · [13] rx_empty |
| 0x3 | BUF_SPLIT | [4:0] TX region size 1 … DEPTH-1 (reset DEPTH/2). Applied at reset or when both regions are flushed together |

An engine push to a full RX region drops the word and pulses RX_OVERRUN. An auto-RX word that
collides with an engine push in the same cycle is dropped the same way (RX_OVERRUN, see §6).

**Corner behaviours (accepted interpretation).**
* While `GEN` = 0 the buffer is held empty: a host write to `BUF_TXDATA` is lost without a flag. Set `GEN` first.
* `BUF_SPLIT` writes are clamped (0 → 1, ≥ DEPTH → DEPTH−1) and read back the *programmed* value, not
  necessarily the active one. A double flush applies the split also while `soft_rst` holds `GEN` = 0.
* All four event pulses (tx_became_empty, rx_became_nonempty, rx_overrun, tx_overflow) are registered:
  they are high in the cycle after the event. Precedence per region: soft reset > flush > push/pop.
* Full/empty are judged on the state before the clock edge: a push into a full region is dropped
  (with overflow/overrun) even if a pop happens in the same cycle, and a pop of an empty region is
  ignored even if a push happens in the same cycle. Push and pop together on a region that is
  neither full nor empty keep the count.

## 11. Inter-block connections (fills the 7 Nov tables)

| From | To | Signal | Carries |
|---|---|---|---|
| Pin (clk) | all | `clk` | System clock |
| Supervisor | all | `rst_n_sync` | Synchronized reset |
| Supervisor | engine, framers, CRC, buffer | `soft_rst` | GEN = 0 hold |
| WB decoder | every slave | `reg_sel/we/addr/wdata` | Register access |
| every slave | WB decoder | `reg_rdata` | Read data |
| BRG | Tx/Rx framer, engine | `x16_tick` | Bit-cell tick |
| BRG | Clk_out arbiter | `baud_clk(_n)`, `sclk`, `clk_x16(_n)` | Free-running waveforms |
| Config regs | Tx/Rx framer, engine, CRC | FMT/TIM/LINE/CRC fields | Protocol description |
| Program mem | engine | `pm_data` | Current step |
| Engine | Tx framer | `tx_start`, frame fields, `set_*`, `coding_reset` | Frame command / SET |
| Engine | Rx framer | `rx_arm`, frame fields | Receive command |
| Tx framer | Rx framer | `samp_strobe` | Lockstep sampling |
| Tx framer | engine | `tx_ready`, `tx_idle`, `arb_lost` | Status |
| Rx framer | engine | `rx_done`, `rx_word_valid`, `rx_word`, error pulses, `eop` | Result |
| Tx/Rx framer | CRC unit | `crc_valid`, `crc_bit` | Data bits |
| CRC unit | engine, Tx framer | `crc_out`, `crc_ok` | Value / check |
| Engine ↔ Buffer | | `tx_pop/tx_head/tx_empty`, `rx_push/rx_data/rx_full` | FIFO data |
| Tx framer | Clk_out / CS / Pin mux | `line_lvl/oe[3:0]` | Logical line states |
| Pin mux | Tx/Rx framer, engine | `dat_in`, `aux_in`, `clk_in`, `pad_in_sync` | Synchronized inputs |
| all | IRQ aggregator | 16 event pulses | Interrupt sources |
| IRQ aggregator | Supervisor | `irq_status` | Halt policy |
| Supervisor | engine | `run`, `step`, `start_pc`, `halt_req`, X/Y writes | Run control |

## 12. Module contracts (RTL file per row)

All files: `src/<module>.v`, Verilog-2001, `` `timescale 1ns/1ps ``,
async active-low `rst_n`, plus a synchronous `soft_rst` (active high) where listed.

### 12.1 `tx_framer`

![Figure - Tx framer datapath](figures/tx_framer_datapath.svg)
```verilog
module tx_framer #(parameter BUS_W = 16) (
  input  wire clk, rst_n, soft_rst, tick, abort,
  input  wire [4:0] cell_len_m1, dout_t, samp_t, cka_t, cki_t,
  input  wire ck_base, ck_en, stretch_en, diff_en, nrzi_en, arb_en,
  input  wire no_arb,                       // per frame, captured with the frame / slot: never arbitrates
  input  wire [2:0] stuff_n,
  input  wire coding_reset,
  // frame command (accepted when start && ready)
  input  wire start,
  input  wire [BUS_W-1:0] data,
  input  wire [3:0] nbits_m1,
  input  wire lsb_first, start_bit_en,
  input  wire [1:0] parity, stop_bits,
  input  wire crc_en, use_crc,              // use_crc: data := crc_word when the frame starts
  input  wire [15:0] crc_word,
  output wire ready, idle,
  output reg  done, samp_strobe, arb_lost, crc_valid, crc_bit,
  // engine SET
  input  wire set_we,
  input  wire [3:0] set_mask, set_lvl, set_oe,
  input  wire dat_in, clk_in,
  output reg  [3:0] line_lvl, line_oe
);
```
* Frame = [start bit (level 0)] + data cells + [parity cell] + [stop cells (level 1)], plus stuff cells. Data order per lsb_first.
* Stuffing: after a data bit that makes the run of logical 1s equal `stuff_n` (≠ 0), insert a logical-0 cell. The counter persists across frames until `coding_reset` / `soft_rst`.
* NRZI (all cells): new level = bit ? level : ~level. Otherwise level = bit.
* DAT = line_lvl[0]. With diff_en, line_lvl[1] = ~line_lvl[0] whenever DAT is updated. CLK = line_lvl[2] when ck_en.
* `samp_strobe` and `crc_valid/crc_bit` fire only on data cells (`crc_valid` at dout_t, if crc_en).
* `arb_lost`: on a data cell at samp_t, if arb_en and the DAT level driven is 1 but dat_in = 0, abort the frame and release DAT and CLK (lvl 1). **A frame issued by `XF` with T = 0 (listen-only: ACK slot, read data) never arbitrates** (`no_arb` port, captured with the frame and its queue slot). *(Found by the I2C system test; in this revision.)* With the frame lost, the slot is dropped, DAT and CLK are released to 1 (even if `ck_base` = 0), and a `start` arriving in the same cycle is dropped as well.
* `done` pulses at the tick that ends the last cell. If a frame is queued, it starts on that same tick.
* `abort`/`soft_rst`: clear the frame and slot. `soft_rst` also sets line_lvl = 4'h7 (CS not selected), line_oe = 0 and clears the stuff run counter. If a frame had **started**, `abort` also parks the lines it owns: DAT = 1, AUX = 0 when `diff_en`, CLK = `ck_base` when `ck_en` (no spurious clock edge); `line_oe`, lines the framer does not drive and the stuff run counter are untouched. An abort with no started frame changes no line.
* `use_crc` data is `crc_word` sampled in the cycle the frame becomes active. In the top the CRC result is registered once before it reaches `crc_word` (timing), so `crc_word` follows the CRC register by two `clk` cycles; the last CRC-fed data cell must end at least that long before the CRC frame starts (always true for cells of ≥ 2 ticks).
* `parity` = 3 is treated as odd; the parity bit is computed from the active frame registers when the parity cell is selected.

### 12.2 `rx_framer`
```verilog
module rx_framer #(parameter BUS_W = 16) (
  input  wire clk, rst_n, soft_rst, tick, abort,
  input  wire dat_in, aux_in,
  input  wire [4:0] cell_len_m1, samp_t,
  input  wire idle_lvl, maj_en, resync_en, nrzi_en, se0_en,
  input  wire [2:0] stuff_n,
  input  wire [15:0] timeout,
  input  wire coding_reset,
  // per-frame fields, latched at arm
  input  wire async_mode, pkt_mode,
  input  wire [3:0] nbits_m1,
  input  wire lsb_first, start_bit_en,
  input  wire [1:0] parity, stop_bits,
  input  wire crc_en,
  input  wire arm, auto_en, samp_strobe,
  output wire busy,
  output reg  done, word_valid, word_auto,   // word_auto: word_valid of an auto-armed frame
  output reg  [BUS_W-1:0] word,
  output reg  parity_err, frame_err, stuff_err, timeout_err, eop,
  output reg  crc_valid, crc_bit
);
```
* **Sync** (async_mode = 0): sample dat_in on each samp_strobe. After nbits, pulse `word_valid` + `done`.
* **Async frame** (UART): hunt for dat_in = idle_lvl, then a transition to ~idle_lvl. The edge sets phase 0. Check the start bit at samp_t: if wrong, it was a false start, keep hunting. Then sample data, parity and stop cells at samp_t (majority of samp_t-1/samp_t/samp_t+1 when maj_en, decided at samp_t+1). A bad stop bit → frame_err. A bad parity → parity_err. `word_valid` + `done` after the last stop sample.
* **Async packet** (USB): hunt for idle, then a transition to "not idle and not SE0". The packet stays open across arms. Each arm returns one word (nbits) or ends with `eop`. NRZI decode (bit = sample == previous sample). Destuff after `stuff_n` ones (a 1 there → stuff_err). SE0 (dat_in = 0 & aux_in = 0 with se0_en) at a sample → `eop` + `done`, and the packet closes. resync_en: every dat_in transition re-zeros the phase. A word completing while not armed → frame_err.
* timeout ≠ 0: while hunting, count ticks. At `timeout` → `timeout_err` + `done`.
* `auto_en` (async frame mode only): re-arm whenever idle, with the live per-frame inputs. `word_auto` pulses together with `word_valid` when the word belongs to an auto-armed frame; the top pushes exactly those words into the RX region, so a frame that completes after `auto_en` was cleared is still pushed. Clearing `auto_en` cancels an auto arm that is still hunting (no done). An explicit `arm` is never cancelled by `auto_en`.
* Async frame mode always has a start cell (`start_bit_en` is not used); parity 3 = odd. See §6 for auto-RX.
* Words are right-aligned. Bit 0 = first bit when LSB-first.
* crc_valid/crc_bit: every decoded data bit while the current arm has crc_en.

### 12.3 `crc_unit`
```verilog
module crc_unit #(parameter BUS_W = 16) (   // BUS_W is carried for uniformity, unused
  input  wire clk, rst_n, soft_rst, init,
  input  wire [3:0] width_m1, input wire reflect,
  input  wire [15:0] poly, init_val, xorout, residue,
  input  wire bit_valid, bit_in,
  output wire [15:0] crc, crc_out,   // crc_out = (crc ^ xorout) & mask
  output wire crc_ok                 // crc == residue (masked)
);
```
Reflected: `fb = crc[0]^bit; crc = (crc >> 1) ^ (fb ? reflect_W(poly) : 0)`.
Normal: `fb = crc[W-1]^bit; crc = ((crc << 1) ^ (fb ? poly : 0)) & mask`.

### 12.4 `msg_buffer`
`#(BUS_W, BUF_AW)`. Ports: `clk, rst_n, soft_rst`, register bus (offsets §10),
`flush_tx, flush_rx`, engine `eng_tx_pop` / `eng_tx_data` / `tx_empty`, `eng_rx_push` /
`eng_rx_data` / `rx_full`, the status outputs `tx_full`, `rx_empty`, `tx_count`, `rx_count`, and the
registered pulses `tx_became_empty`, `rx_became_nonempty`, `rx_overrun`, `tx_overflow`.

### 12.5 `irq_aggregator`
`#(BUS_W, N_SRC=16)`. Ports: `clk, rst_n`, register bus (§8.3), `src_set[N_SRC-1:0]`,
`irq`, `status[N_SRC-1:0]`.

### 12.6 `pin_mux`
`#(BUS_W, N_PADS, N_CS)`. Ports: `clk, rst_n`, register bus (§9), `line_lvl/line_oe[3:0]`
(L2 already replaced by the Clk_out output), `cs_lvl/cs_oe[N_CS-1:0]`, `pad_out/pad_oe/pad_in`,
`dat_in, aux_in, clk_in, pad_in_sync[N_PADS-1:0]`, plus outputs `clk_src[2:0]`, `cs_cfg[4:0]`.

### 12.7 `clk_out_arbiter`, `cs_arbiter`
Combinational muxes per §9. `clk_out_arbiter.clk_oe` is always the framer's `line_oe[2]` (see §9);
both modules carry an unused `BUS_W` parameter.

### 12.8 `step_decoder`, `prog_mem`, `proto_cfg_regs`, `system_supervisor`, `wb_bus_decoder`
Per §4, §6, §7, §8.

## 13. Verification architecture

```
tb_pe_<proto>.v ── Wishbone host BFM (tasks wb_write/wb_read) ── DUT ── pads ── protocol BFM / reference model
                       │                                                         │
                       └──────────── scoreboard (expected vs observed) ◄────────┘
```
* Unit tbs per block (`tb_<module>.v`).
* System tbs: `tb_pe_regs`, `tb_pe_uart`, `tb_pe_spi`, `tb_pe_i2c`, `tb_pe_usb`. Programs come from the assembler (`.pasm` → `.hex` in `firmware/`).
* Every tb prints `PASS:`/`FAIL:` via `tb/models/tb_utils.vh` and records its `$random` seed.

## 14. Known limitations (v1)

1. Program memory is flop-based (128 × 16 = 2048 flops). SRAM macro is a Stage-10 trade-off.
2. One engine → one protocol at a time. Full duplex is only for async-RX + TX (UART).
3. Slave modes (SPI slave, I2C target, USB device) can be written with `WAIT PIN` + `XF`, but they are limited to ≤ Fclk/8 edge rates and are not in the v1 regression.
4. USB-LS at 100 MHz runs at +1.01 % (within ±1.5 %). 96/72/48 MHz clocks give exact rates.
5. (closed in 2.0: the BRG tri-state bus is gone.)

## 15. Implementation and ASIC hand-off notes

**Integration requirements.**
1. The Wishbone inputs `wb_*` are treated as **synchronous to `clk`** (no synchronizer). The host must
   be in the `clk` domain or bring its own synchronization.
2. `rst_n` is the only asynchronous input besides `pad_in`; both are synchronized inside (`rs1/rs2`
   reset synchronizer, `pin_mux` 2-flop pad synchronizers). Every other flop uses `rst_n_sync`.
3. The program memory and the message buffer array are **not reset** (memory arrays, by design). The
   host must write program memory before `RUN`; a read of a never-written word is undefined.
4. There is no internal tri-state net (BRG V4, section 8.1).
5. Reset tree: `rst_n_sync` fans out to ~900 flops and needs a buffered tree; the synchronizer flops
   (`rs1/rs2`, `pin_mux` `sync1/sync2`) should be marked don't-touch / async-register for CTS and STA;
   a DFT reset-bypass mux is needed in scan mode.
6. Simulation-only constructs (`$readmemh`, the `BUS_W` and `N_PADS` checks) are wrapped in
   `` `ifndef SYNTHESIS ``.

**Constraints** (`constraints/protocol_emulator.sdc`): `create_clock -period 10` on `clk`
(100 MHz nominal), `derive_clock_uncertainty`, false paths from `rst_n` and `pad_in[*]`, and
**assumed** I/O budgets of 2.0 ns max input delay on the Wishbone inputs and 2.0 ns max output delay
on `wb_dat_o`, `wb_ack_o`, `irq`, `pad_out`, `pad_oe` (0 ns min). These budgets are placeholders until
the host interface timing is fixed; the pad locations of the FPGA check build are unassigned.

**Synthesis status** (Quartus 20.1 Lite, EP4CE22F17C6, `constraints/protocol_emulator.sdc`,
results in `docs/reports/quartus/`): 0 latches, 0 loops, 0 unconstrained paths, no `no_clock`; the only
synthesis warnings left are the tri-state and RAM-inference notes. Dead state removed by synthesis
(17 registers: the `kind` encoding of the Tx framer and the unused top bit of the buffer split
registers) is harmless; a future cleanup may replace `kind` by a single `is_data` flag.
Critical-path work done in revision 1.2: the CRC unit mask / reversed polynomial need no adder,
the CRC profile select is a plain register (`crc_init` is delayed one `clk`, §7 item 7), the CRC word
and the Tx parity bit are no longer computed in the frame-load path, the first cell of a frame is
selected without the length arithmetic, and the arbitration-loss effects are applied last so they no
longer gate the frame / slot load enables.

| Setup, `clk` = 10 ns | Rev 1.0 RTL | Rev 1.2 RTL |
|---|---|---|
| Restricted Fmax (slow 85 °C) | 65.84 MHz | 77.97 MHz |
| Worst setup slack slow 85 °C / TNS | −5.189 ns / −1037.9 | −2.826 ns / −246.7 |
| Worst setup slack slow 0 °C / TNS | −3.626 ns / −482.7 | −1.733 ns / −71.7 |
| Worst setup slack fast 0 °C | +1.444 ns | +1.645 ns |
| Hold, recovery, removal, min pulse width (all corners) | pass | pass |

**100 MHz is not yet met on this FPGA at the slow corners.** What is left: (a) paths to the pads
(`x_q` → CS arbiter / pin mux → `pad_out`/`pad_oe`, ≈ 5 ns of logic plus the FPGA I/O buffer of ≈ 4.2 ns
inside the assumed 2 ns output budget: worst slack −2.8 ns), and (b) the engine's combinational fetch /
decode loop (program-memory read 2.5 ns, decode, then the live Rx / Tx frame fields into the framers:
worst register-to-register slack about −1.7 … −2.4 ns depending on placement). Both are RTL depth,
not library effects, so a faster ASIC library shortens them but does not remove them; the next steps are
registering the pad outputs (one clock of extra latency on every pad) and registering the engine →
framer command bus. The unmet paths are known and listed here, they are not hidden by the constraints.

## 16. Change log

| Rev | Date | Changes |
|---|---|---|
| 1.0 | 2026-12-10 | Baseline. |
| 1.1 | 2026-12-10 | (in text) `no_arb` per-frame flag in the Tx framer (found by the I2C system test). |
| 1.2 | 2026-12-11 | **RTL**: `SUP_X/SUP_Y` writes honoured while `GEN` = 0 (soft reset clears X/Y once); `XF` T=0,R=0,C=1 feeds the CRC; auto-RX collision with an engine push raises RX_OVERRUN; auto-RX clamps `stop_bits` 3 to 2; `crc_init` strobe delayed one `clk`, `crc_sel` is a plain register; CRC word registered in the top; Tx framer restructuring for timing (no parity / mask arithmetic at frame load, first-cell select, deferred arbitration loss); lint clean-ups (`pin_mux` loop variable, task-local init, sized constants, simulation-only blocks in `translate_off`). **Doc**: program-memory window (§4), `N_PADS` ≤ 12 (§3.1), BRG enable gating (§5), FMT notes and auto-RX (§6), accepted engine behaviours (§7), `SUP_CTRL` semantics (§8.2), IRQ set-wins (§8.3), CLK output enable, `PAD_IN` (§9), buffer corner cases (§10), module port blocks (§12), integration / ASIC notes (§15). |
| 2.0 | 2026-12-15 | **Chip level added** (section 17): pin map, SPI host port, 60 MHz clock, `tt_um_pinakin340_protocol_emulator`, `spi_wb_bridge`. **RTL**: `baud_rate_gen` V4 with split data ports (§8.1); status outputs `rst_n_sync_o`, `eng_running_o`, `eng_fault_o` on the engine block (§3.2); simulation-only code guarded by `` `ifndef SYNTHESIS `` (§15). No change to the register map, the ISA or any cycle count. |
| 2.1 | 2026-12-16 | **RTL**: the CS line (L3) resets to level 0, not selected, instead of 1. Before, a pad could show a short low pulse on CS when its driver was turned on or the chip was soft-reset. Found by the gate-level run of the SPI tests. `pad_out` / `pad_oe` timing noted in section 9 |

## 17. Chip level (Tiny Tapeout, IHP CMOS5L)

### 17.1 Structure and clock

`tt_um_pinakin340_protocol_emulator` = one `protocol_emulator_top` (default parameters) + one `spi_wb_bridge`
+ the pin map below. One clock domain, **60 MHz**. `rst_n` is asynchronous and synchronized inside.

| Protocol | Rate | R x CELL at 60 MHz | Error |
|---|---|---|---|
| USB low speed | 1.5 Mb/s | 5 x 8 = 40 | exact |
| I2C fast mode | 400 kHz | 15 x 10 = 150 | exact |
| I2C standard mode | 100 kHz | 75 x 8 = 600 | exact |
| UART | 115200 | 65 x 8 = 520 | +0.16 % |

### 17.2 Pins

| Pin | Dir | Function |
|---|---|---|
| `ui[0]`, `ui[1]`, `ui[2]` | in | Host SPI: SCK, CS_n, MOSI |
| `ui[3]` | in | Unused |
| `uo[0]` | out | Host SPI: MISO (always driven, 0 while CS_n is high) |
| `uo[1]` | out | `irq`, active high |
| `uo[2]`, `uo[3]` | out | Engine running, engine fault |
| `uio[7:0]` | bidir | PAD0-PAD7: `uio_out` = `pad_out`, `uio_oe` = `pad_oe`. All released after reset |
| `ui[7:4]` | in | PAD8-PAD11, input half |
| `uo[7:4]` | out | PAD8-PAD11, output half. A released pad (`pad_oe` = 0) drives **1**, because these pins have no output enable |

PAD8-PAD11 are separate input and output pins: what is driven on `uo[4+i]` is not seen on `ui[4+i]`.
`ena` is ignored.

### 17.3 SPI host port (`spi_wb_bridge`)

SPI mode 0 (SCK idles low, sample on the rising edge, change on the falling edge), MSB first, words of `BUS_W` bits.
Mode 3 (SCK idles high) also works, because both modes sample on the rising edge.
The inputs are oversampled with `clk` through 2-flop synchronizers.

**Frame:** CS_n low, one command word, any number of data words, CS_n high.

| Command bit | Name | Meaning |
|---|---|---|
| `BUS_W-1` (15) | WR | 1 = write, 0 = read |
| `BUS_W-2` (14) | INC | 1 = word address + 1 after every data word (wraps at 2^`ADR_W`); 0 = same address every time (FIFO access) |
| `BUS_W-3` ... `ADR_W` (13:10) | - | Reserved, send 0, ignored |
| `ADR_W-1:0` (9:0) | ADR | Word address, section 4 |

* **Write:** each complete data word makes exactly one register write. A word cut short by CS_n is discarded.
  A frame with a command and no data writes nothing.
* **Read:** completing the command makes exactly one register read; its value is the first data word. While a data
  word is being read, the host sends **1 in the last bit (bit 0)** of MOSI to ask for one more word and **0** to end.
  Other MOSI bits are ignored. Words clocked out beyond what was asked for read 0 and cause no access, unless their own
  last MOSI bit is 1: that bit asks for a word in every read data word, so hold MOSI low after the last request.
  So a read of `BUF_RXDATA` pops exactly the words asked for. Once a word is asked for it is popped, even if CS_n
  goes high before it is read.
* **MISO** shows 0x5045 (`HELLO`, the same value as `SUP_ID`) during the command word, as a link check. It is 0 during write
  data words and while CS_n is high.
* CS_n high aborts the frame at any bit and resets the bit counter. An access that has started still completes.

**Timing** (T = one `clk` period):

| Parameter | Limit |
|---|---|
| SCK high time, SCK low time | >= 5 T each, so SCK <= `clk` / 10 = 6 MHz at 60 MHz |
| CS_n low to first SCK rise; last SCK edge to CS_n high; CS_n high time | >= 5 T each |
| MOSI setup and hold around the SCK rise | >= 2 T each |
| MISO valid after the SCK falling edge (or CS_n falling edge, for the first bit) | 3 to 4 T |

```verilog
module spi_wb_bridge #(parameter BUS_W = 16, ADR_W = 10, parameter [BUS_W-1:0] HELLO = 16'h5045) (
  input  wire clk, rst_n,                           // rst_n already synchronized
  input  wire spi_sck, spi_cs_n, spi_mosi, output wire spi_miso,
  output reg  wb_cyc_o, output wire wb_stb_o, output reg wb_we_o,       // Wishbone B4 classic master
  output reg  [ADR_W-1:0] wb_adr_o, output reg [BUS_W-1:0] wb_dat_o,
  input  wire [BUS_W-1:0] wb_dat_i, input wire wb_ack_i);              // ack within 2 T of the strobe
```
