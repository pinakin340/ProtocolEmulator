# Protocol Emulator ASIC: programming guide

| | |
|---|---|
| Document | PE-PG-001 |
| Revision | 1.1 (2026-12-15): chapter 9 rewritten around tested programs, 60 MHz chip |
| Status | Released with RTL v1 |
| Related | PE-ARCH-001 (02, normative register map and ISA), PE-DS-001 (04, datasheet), PE-ASM (03, assembler), PE-VR-001 (06, verification) |

This guide shows how a host programs the chip for a protocol. Every program in chapters 4 to 7 is the
**exact firmware that passes the system regression** (`firmware/*.pasm`, run by
`tb_pe_uart`, `tb_pe_spi`, `tb_pe_i2c`, `tb_pe_usb`). The register values that each testbench writes
before starting a program are summarised in the datasheet, section 11. The exact sequences are in the
testbench sources.

![Figure 1 - Protocol emulator top-level block diagram](figures/system_block_diagram.svg)

## 1. Programming model

* **Host access.** The host is a Wishbone B4 classic master with 16-bit data and word addresses. Each access
  takes one wait state. The address map is in spec section 4 and the datasheet, section 6.
* **Program memory.** 128 x 16-bit instructions at word addresses 0x100 to 0x17F. Load the program only while
  the engine is halted.
* **Engine.** It executes one instruction per `clk` cycle unless the instruction stalls (`WAIT`, `XF`,
  `PULL`/`PUSH`, `IRQ n,WAIT`). Registers: `PC`, `X`, `Y` (16-bit) and `LR`. Sticky flags: RXERR, ARB, TMO, EOP.
* **Time base.** The BRG `x16_tick` fires every R = 2·BRGr+1 clocks. A bit cell is CELL = cell_len_m1+1 ticks,
  so the bit rate is Fclk / (R × CELL). Framer line changes are registered one clock after the tick.
  Pad inputs reach the logic 2 to 3 clocks after they change (2-flop synchronizer).
* **Lines.** The engine drives 4 logical lines with `SET`: L0 DAT, L1 AUX, L2 CLK and L3 CS. The pin mux maps
  them to pads, in push-pull or open-drain mode and optionally inverted.
* **Buffers.** The message buffer is split into a TX region (host to engine) and an RX region (engine to host)
  by `BUF_SPLIT`.

![Figure 2 - The four events inside one bit](figures/bit_cell_timing.svg)

![Figure 3 - The same bit for four protocols](figures/bit_cell_protocols.svg)

## 2. Bring-up sequence

The order below is the one all system testbenches use (`tb/models/wb_host_bfm.vh`).

1. Release `rst_n`. `SUP_CTRL.GEN` = 0 holds the engine, framers, CRC unit and buffer in soft reset.
2. **Baud rate generator.** Write `BRG_BAUD` (0x020) = BRGr, then `BRG_CTRL` (0x021) = 0x0001 (EN), plus the
   waveform output enables if a BRG clock goes to a pad.
3. **Pads.** Write `PADn` (0x050+n) with fsel / open_drain / invert, and `IN_SEL` (0x05C) for dat_in / aux_in / clk_in.
   Use `CLK_SRC` (0x05D) = 0 for a protocol-timed clock, and `CS_CFG` (0x05E) for the chip-select target.
4. **Protocol description.** Write `FMT0`/`FMT1` (0x030/0x031), `TIM0`/`TIM1` (0x032/0x033), `LINE` (0x034),
   the CRC profiles (0x035 to 0x040), `ADR` (0x03A) and `RX_TMO` (0x03B).
5. **Buffer split.** Write `BUF_SPLIT` (0x063), then set `FLUSH_TX` and `FLUSH_RX` together in `SUP_CTRL`.
6. **Program.** Write the assembled words to 0x100+n.
7. **Interrupts.** Write `IRQ_ENABLE` (0x011), and `SUP_HALT_MASK` (0x003) for automatic halt on errors.
8. **Run.** Set `SUP_CTRL.GEN` = 1. Write `SUP_X`/`SUP_Y` (0x005/0x006) if the program takes parameters.
   Write `SUP_START_PC` (0x002), then set `SUP_CTRL.RUN` = 1.
9. **Service.** Push TX data (`BUF_TXDATA` 0x060), pop RX data (`BUF_RXDATA` 0x061), read `IRQ_ID` (0x012) and
   clear `IRQ_STATUS` (0x010) by writing 1s.

Generic host driver (C-like):

```
void pe_boot(const uint16_t *prog, int n, uint16_t start_pc) {
    wb_write(0x000, 0x0000);                  /* GEN=0: soft reset           */
    for (int i = 0; i < n; i++) wb_write(0x100 + i, prog[i]);
    wb_write(0x002, start_pc);                /* SUP_START_PC                */
    wb_write(0x000, 0x0001);                  /* GEN=1                       */
    wb_write(0x000, 0x0003);                  /* GEN=1, RUN=1                */
}
int pe_wait_halt(void) {                      /* returns IRQ_STATUS          */
    while (wb_read(0x001) & 1) ;              /* SUP_STATUS.running          */
    return wb_read(0x010);
}
```

Assemble a program with: `python -I tools/peasm.py prog.pasm -o prog.hex -l prog.lst`.

## 3. Baud rate generator

![Figure 4 - Baud rate generator](figures/brg_circuit.svg)

At 100 MHz: UART 115 200 Bd uses R = 27, CELL = 32 (0.47 % error). USB-LS uses R = 11, CELL = 6 (+1.01 %).
I2C 400 kHz uses R = 25, CELL = 10. SPI 25 MHz uses R = 1, CELL = 4. The odd-only R is compensated by the
free choice of CELL (1 to 32). Datasheet section 5 has full bit-rate tables.

## 4. UART

**Pads:** pad0 = TX (fsel DAT, push-pull), pad1 = RX (`IN_SEL.dat_in` = 1). **Timing:** `TIM0` with dout_t = 0
and samp_t = CELL/2. **LINE:** maj_en = 1 (3-sample majority), rx_idle_lvl = 1. **FMT:** start_bit_en = 1,
LSB first, parity and stop bits as required. FMT1 is the auto-RX profile.

### 4.1 Transmit loop

Source: `firmware/uart_tx.pasm` (verified)

```
; uart_tx.pasm - UART transmit loop (checklist U1-U4)
; Bytes come from the TX FIFO (host pushes over Wishbone). Frames queue back to
; back through the one-deep slot. The host stops the engine with SUP_CTRL.RUN=0.
            SET  DAT=1          ; drive DAT high (idle), oe = 1
loop:       XF   TX=FIFO        ; wait for a free slot and a non-empty FIFO
            JMP  loop
```

### 4.2 Receive with auto-RX

Source: `firmware/uart_rx.pasm` (verified)

```
; uart_rx.pasm - UART receive with the autonomous auto-RX framer (U1, U5, U8)
; Received words are pushed into the RX FIFO by the Rx framer itself (FMT1 profile).
            CTL  AUTORX_ON
spin:       JMP  spin
```

### 4.3 Full duplex (auto-RX plus TX loop)

Source: `firmware/uart_fd.pasm` (verified)

```
; uart_fd.pasm - full duplex UART (U6): auto-RX plus the engine TX loop
            CTL  AUTORX_ON
            SET  DAT=1
loop:       XF   TX=FIFO
            JMP  loop
```

### 4.4 Receive through the engine (`XF RX`) and error branches

Source: `firmware/uart_rx_xf.pasm` (verified)

```
; uart_rx_xf.pasm - engine driven asynchronous receive (XF RX=FIFO, FMT1 profile)
; A parity / framing error sets the sticky RXERR flag: JMP RXERR clears it and
; raises engine IRQ 0 for the host.
loop:       XF   RX=FIFO P=1
            JMP  RXERR, err
            JMP  loop
err:        CTL  CLRERR
            IRQ  0
            JMP  loop
```

### 4.5 Break

Source: `firmware/uart_brk.pasm` (verified)

```
; uart_brk.pasm - break generation (U7): SET DAT=0, WAIT CELLS n, SET DAT=1
; Sequence on the wire: idle, break of 13 bit times, byte (FIFO), break of 25
; bit times, byte (FIFO). The host pre-loads two bytes in the TX FIFO.
            SET  DAT=1
            WAIT CELLS 3        ; idle before the break
            SET  DAT=0          ; break start
            WAIT CELLS 13       ; 13 bit times low (>= 12)
            SET  DAT=1
            WAIT CELLS 3        ; line recovers
            XF   TX=FIFO
            WAIT TXIDLE
            WAIT CELLS 1
            SET  DAT=0
            WAIT CELLS 25       ; long break
            SET  DAT=1
            WAIT CELLS 3
            XF   TX=FIFO
            WAIT TXIDLE
            HALT
```

Errors: parity → IRQ 8, framing → IRQ 9, RX overrun → IRQ 7. In firmware, `JMP RXERR` tests the sticky flag.

![Figure 5 - Tx framer datapath](figures/tx_framer_datapath.svg)

## 5. SPI master

**Pads:** pad0 = MOSI (DAT), pad1 = MISO (`IN_SEL.dat_in` = 1), pad2 = SCLK (CLK, `CLK_SRC` = 0),
pads 3 to 9 = CS0 to CS6 (fsel 4 to 10). FMT0 is sync (rx_async = 0), 8 bits MSB first.

| Mode | CPOL | CPHA | dout_t | cka_t | cki_t | samp_t | ck_base |
|---|---|---|---|---|---|---|---|
| 0 | 0 | 0 | 0 | CELL/2 | 0 | CELL/2 | 0 |
| 1 | 0 | 1 | 0 | 0 | CELL/2 | CELL/2 | 0 |
| 2 | 1 | 0 | 0 | CELL/2 | 0 | CELL/2 | 1 |
| 3 | 1 | 1 | 0 | 0 | CELL/2 | CELL/2 | 1 |

![Figure 6 - The four SPI modes](figures/spi_modes.svg)

`cki_t` = 0 means "until the end of the cell". Chip select: `CS_CFG.target`, or `use_x` = 1 to select the
target from X[2:0] at run time.

### 5.1 Full-duplex burst under one chip select

Source: `firmware/spi_master.pasm` (verified)

```
; spi_master.pasm - SPI master burst firmware (checklist S1..S6), used by tb_pe_spi
;
; The host configures FMT0/FMT1 / TIM0 / TIM1 / pin mux / CS_CFG for the SPI mode under test and
; pushes the transmit words into the TX FIFO.  The program frames them with one chip select:
;
;   idle levels -> CS asserted -> cs setup -> one full duplex frame per TX FIFO word
;   -> wait for the last frame to leave -> cs hold -> CS released -> HALT
;
; Four entry points: they differ in the CLK idle level (CPOL) and in the format profile that
; XF uses (P=0 = FMT0, P=1 = FMT1):
;   word  0  cpol0_p0 : SCLK idles low,  FMT0
;   word 16  cpol1_p0 : SCLK idles high, FMT0
;   word 32  cpol0_p1 : SCLK idles low,  FMT1
;   word 48  cpol1_p1 : SCLK idles high, FMT1
; X is loaded from the ADR register so the host can drive the CS_CFG.use_x selection
; (CS target = X[2:0]); with use_x = 0 the X value is simply unused.
        .equ SU_TICKS 4             ; chip select set-up / hold, in BRG ticks

; ---- CPOL 0, profile 0 -------------------------------------------------------------------
cpol0_p0:   MOV  X, ADR             ; X <- ADR (CS target when CS_CFG.use_x = 1)
            SET  DAT=0, CLK=0, CS=0 ; drive idle levels: MOSI low, SCLK = CPOL 0, CS inactive
            WAIT TICKS SU_TICKS
            SET  CS=1               ; assert the selected chip select
            WAIT TICKS SU_TICKS     ; CS set-up before the first SCLK edge
burst00:    XF   TX=FIFO RX=FIFO P=0 ; one word out and one word in, in lockstep
            JMP  TXNE, burst00      ; more words queued -> next frame, same CS
            WAIT TXIDLE             ; last frame fully out (SCLK back at idle)
            WAIT TICKS SU_TICKS     ; CS hold after the last SCLK edge
            SET  CS=0               ; release the chip select
            WAIT TICKS SU_TICKS
            HALT

; ---- CPOL 1, profile 0 -------------------------------------------------------------------
            .org 16
cpol1_p0:   MOV  X, ADR
            SET  DAT=0, CLK=1, CS=0 ; SCLK idles high (CPOL 1)
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
burst10:    XF   TX=FIFO RX=FIFO P=0
            JMP  TXNE, burst10
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

; ---- CPOL 0, profile 1 -------------------------------------------------------------------
            .org 32
cpol0_p1:   MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
burst01:    XF   TX=FIFO RX=FIFO P=1
            JMP  TXNE, burst01
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

; ---- CPOL 1, profile 1 -------------------------------------------------------------------
            .org 48
cpol1_p1:   MOV  X, ADR
            SET  DAT=0, CLK=1, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
burst11:    XF   TX=FIFO RX=FIFO P=1
            JMP  TXNE, burst11
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

; ---- write only, queued back to back (T=1, R=0): CPOL 0 / CPOL 1 --------------------------------
            .org 64
wr_cpol0:   MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
wrb0:       XF   TX=FIFO            ; accepted into the one-deep slot while the previous frame runs
            JMP  TXNE, wrb0
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 80
wr_cpol1:   MOV  X, ADR
            SET  DAT=0, CLK=1, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
wrb1:       XF   TX=FIFO
            JMP  TXNE, wrb1
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

; ---- read only (T=0 sends all ones, R=1), Y+1 frames (host writes SUP_Y before RUN) ----------------
            .org 96
rd_cpol0:   MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
rdb0:       XF   RX=FIFO
            JMP  YDEC, rdb0         ; Y != 0 -> next frame (Y counts down to 0): Y+1 frames
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 112
rd_cpol1:   MOV  X, ADR
            SET  DAT=0, CLK=1, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
rdb1:       XF   RX=FIFO
            JMP  YDEC, rdb1
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT
```

### 5.2 Burst with a programmable CRC

Source: `firmware/spi_crc.pasm` (verified)

```
; spi_crc.pasm - SPI master with a programmable CRC profile (tb_pe_spi section [8d])
;
; The host programs the CRC profile registers (CRC0 / CRC1), the SPI mode, the burst length in Y
; (SUP_Y = frames - 1) and the ADR register, pushes the data bytes into the TX FIFO and starts one
; of four entry points:
;   word  0  tx0 : Y+1 data words from the TX FIFO fed to the CRC (profile 0), then the CRC word(s)
;   word 24  tx1 : the same with profile 1
;   word 48  rx0 : Y+1 words read from the slave (data + its CRC) fed to the CRC (profile 0);
;                  engine IRQ0 = CRC ok (residue matched), IRQ1 = CRC bad
;   word 72  rx1 : the same with profile 1
; CPOL 0 only, chip select 0 (CS_CFG target by the host).
        .equ SU_TICKS 4

            .org 0
tx0:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT0           ; CRC register := CRC0 init value
t0l:        XF   TX=FIFO CRC        ; data word out, its bits feed the CRC
            JMP  YDEC, t0l
            XF   TX=CRC             ; CRC word (profile width, order per reflect)
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 24
tx1:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT1
t1l:        XF   TX=FIFO CRC
            JMP  YDEC, t1l
            XF   TX=CRC
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 48
rx0:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT0
r0l:        XF   RX=DROP CRC        ; T=0 (all ones out), word in, its bits feed the CRC
            JMP  YDEC, r0l
            WAIT TXIDLE
            WAIT CYCLES 8           ; let the last bit reach the CRC register
            JMP  CRCBAD, bad0
            IRQ  0                  ; residue matched
            JMP  fin0
bad0:       IRQ  1
fin0:       WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 72
rx1:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT1
r1l:        XF   RX=DROP CRC
            JMP  YDEC, r1l
            WAIT TXIDLE
            WAIT CYCLES 8
            JMP  CRCBAD, bad1
            IRQ  0
            JMP  fin1
bad1:       IRQ  1
fin1:       WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT
```

## 6. I2C master

**Pads:** pad0 = SDA (DAT, open_drain = 1), pad1 = SCL (CLK, open_drain = 1), external pull-ups,
`IN_SEL` dat_in = 0, clk_in = 1. **Timing (CELL 16):** dout_t = 4, cka_t = 8, cki_t = 0, samp_t = 12,
ck_base = 0, ck_en = 1, stretch_en = 1. **LINE:** arb_en = 1. With open drain, lvl 1 means released.
An `XF` with T = 0 (ACK slot, read data) never arbitrates.

START, repeated START and STOP are `SET`/`WAIT` sequences. The address byte comes from `ADR`, and the
ACK bit is read with `XF RX=X N=1`. The "Comm Done" demo is entry 0 of the program below, with
`ADR` = (addr7 << 1) and the ASCII bytes in the TX FIFO.

Source: `firmware/i2c_master.pasm` (verified)

```
; =============================================================================
; i2c_master.pasm - I2C master firmware for the protocol emulator (checklist I1-I8)
;
; Host contract (set up over Wishbone while the engine is halted):
;   chip config  : FMT0 8 bit MSB first sync, TIM0/TIM1 = I2C cell (spec 5), LINE.arb_en = 1,
;                  pad0 = DAT open-drain, pad1 = CLK open-drain, IN_SEL dat_in = pad0, clk_in = pad1
;   ADR register : address byte = (addr7 << 1) | R/W      (entries 0 and 1)
;   Y register   : number of payload bytes - 1 (SUP_Y, written while halted)
;   TX FIFO      : payload bytes
;                    entry 0 (write)      : [reg pointer, data ...]            Y = bytes - 1
;                    entry 1 (read)       : nothing                            Y = bytes to read - 1
;                    entry 2 (write+read) : [reg pointer, (addr7<<1)|1]        Y = bytes to read - 1
;   RX FIFO      : bytes read from the target (entries 1 and 2)
;
; Start addresses (SUP_START_PC):  0 write, 1 read, 2 write pointer + repeated START + read
;
; Exit status (host reads IRQ_STATUS after the engine halted):
;   ENG_IRQ0 (bit 1) : NACK received, STOP was generated, remaining TX FIFO bytes not used
;   ENG_IRQ1 (bit 2) : transaction completed with all ACKs, STOP generated
;   ENG_IRQ2 (bit 3) : arbitration lost, both lines released (hardware also raises ARB_LOST, bit 12)
;   ENG_HALT (bit 0) : always, when the program stops
;
; Subroutines never call other subroutines (single link register).
; =============================================================================
entry_wr:    JMP  wr_txn                ; pc 0
entry_rd:    JMP  rd_txn                ; pc 1
entry_wrrd:  JMP  wrrd_txn              ; pc 2

; ---- write: START, address (ADR), pointer + data from the TX FIFO, STOP ------
wr_txn:      CALL bus_start
             XF   TX=ADR                ; address byte from AdReg (I5)
             CALL ack_chk               ; X <- 9th bit (0 = ACK)
             JMP  XNZ, nack
wr_loop:     XF   TX=FIFO               ; next byte from the TX FIFO
             CALL ack_chk
             JMP  XNZ, nack
             JMP  YDEC, wr_loop         ; Y bytes left?
done:        CALL bus_stop
             IRQ  1                     ; ENG_IRQ1 = completed
             HALT

; ---- read: START, address (ADR, R/W = 1), Y+1 bytes, last one NACKed, STOP ---
rd_txn:      CALL bus_start
             XF   TX=ADR
             CALL ack_chk
             JMP  XNZ, nack
rd_loop:     XF   RX=FIFO               ; 8 clocks, SDA released, target drives it
             JMP  ARB, lost             ; (cannot happen on a correct receive)
             JMP  YDEC, rd_ack          ; more bytes to read: ACK this one
             LD   X, 1                  ; last byte: NACK (X bit 0 -> SDA released)
             XF   TX=X N=1
             JMP  done
rd_ack:      LD   X, 0                  ; ACK: SDA driven low during the 9th clock
             XF   TX=X N=1
             JMP  rd_loop

; ---- write pointer, repeated START, read -------------------------------------
wrrd_txn:    CALL bus_start
             XF   TX=ADR                ; address + W
             CALL ack_chk
             JMP  XNZ, nack
             XF   TX=FIFO               ; register pointer
             CALL ack_chk
             JMP  XNZ, nack
             PULL                       ; X <- (addr7<<1)|1 from the TX FIFO
             CALL bus_rstart
             XF   TX=X                  ; address + R
             CALL ack_chk
             JMP  XNZ, nack
             JMP  rd_loop

; ---- NACK: report to the host, still generate a STOP ---------------------------
nack:        CTL  CLRERR
             IRQ  0                     ; ENG_IRQ0
             CALL bus_stop
             HALT

; ---- arbitration lost: give up the bus (both lines released), report ----------
lost:        SET  DAT=Z, CLK=Z
             CTL  CLRERR
             IRQ  2                     ; ENG_IRQ2
             HALT

; ---- ack_chk: wait for the byte to go out, read the 9th bit into X ---------------
ack_chk:     WAIT TXIDLE                ; byte fully on the wire
             JMP  ARB, lost             ; lost arbitration during the byte
             XF   RX=X N=1              ; 9th clock: SDA released, X <- sampled bit
             JMP  ARB, lost
             RET

; ---- bus_start: idle check, START, SCL low ---------------------------------------
bus_start:   SET  DAT=Z, CLK=Z          ; both lines released (idle)
             WAIT CELLS 1               ; bus free time
             WAIT PIN 1, 1              ; SCL high (nobody stretching / using the bus)
             WAIT PIN 0, 1              ; SDA high
             SET  DAT=0                 ; START: SDA falls while SCL is high
             WAIT CELLS 1               ; START hold time
             SET  CLK=0                 ; SCL low, the framer drives it from here
             RET

; ---- bus_rstart: repeated START (SCL is low on entry) ---------------------------
bus_rstart:  WAIT TXIDLE
             WAIT TICKS 2               ; SDA hold after the SCL fall
             SET  DAT=Z                 ; SDA high while SCL low
             WAIT CELLS 1
             SET  CLK=Z                 ; release SCL
             WAIT PIN 1, 1              ; clock stretching: wait for SCL really high
             WAIT CELLS 1               ; repeated START setup time
             SET  DAT=0                 ; repeated START
             WAIT CELLS 1               ; hold time
             SET  CLK=0
             RET

; ---- bus_stop: STOP (SCL is low on entry) ----------------------------------------
bus_stop:    WAIT TXIDLE
             WAIT TICKS 2               ; SDA hold after the SCL fall
             SET  DAT=0                 ; SDA low while SCL low
             WAIT CELLS 1
             SET  CLK=Z                 ; release SCL
             WAIT PIN 1, 1              ; clock stretching: wait for SCL really high
             WAIT CELLS 1               ; STOP setup time
             SET  DAT=Z                 ; STOP: SDA rises while SCL is high
             WAIT CELLS 1               ; bus free time
             RET
```

Interrupts: NACK → engine IRQ 0 (bit 1). Arbitration loss → ARB_LOST (bit 12); the lines are released and
`JMP ARB` branches. Clock stretching needs no firmware: SCL high time is counted from the moment the pad
reads high.

## 7. Low-speed USB (host side)

**Clock:** BRGr = 5 (R = 11), CELL = 6, samp_t = 3 → 66 clocks per bit = 1.515 Mb/s (+1.01 %).
**Pads:** pad0 = D− (DAT), pad1 = D+ (AUX), `IN_SEL` dat_in = 0, aux_in = 1. Low speed: J = D− high.
**LINE:** nrzi_en, stuff_n = 6, diff_en, se0_en, resync_en, rx_idle_lvl = 1.
**FMT0:** 8 bits LSB first, rx_async = 1, rx_pkt = 1. **CRC0** = CRC16/USB and **CRC1** = CRC5/USB (reset values).

The program sends tokens (SYNC, PID, 11 bits + CRC5, EOP), sends DATA packets (CRC16) and receives
handshake or data packets. Reception uses edge resync, NRZI decode, destuffing, a CRC residue check
(`JMP CRCBAD`) and a timeout (`RX_TMO`, `JMP TMO`).

Source: `firmware/usb_fw.pasm` (verified)

```
; usb_fw.pasm - low-speed USB host packet layer firmware for tb_pe_usb
;
; Host-side configuration (done by the testbench): BRGr=5 (R=11), TIM0 CELL=6 dout_t=0 samp_t=3,
; LINE = nrzi + stuff 6 + diff + se0 + resync + rx_idle_lvl, FMT0 = 8 bit LSB first async packet,
; RX_TMO = 80 ticks, CRC0 = CRC16/USB, CRC1 = CRC5/USB (reset defaults).
; Pads: pad0 = D- (DAT), pad1 = D+ (AUX).  J = DAT 1 / AUX 0.
;
; Entry points (fixed with .org, the testbench loads them as START_PC):
;   0x00 tok   send token : TX FIFO = {PID byte, 11 bit addr/endp word}
;   0x10 dat   send DATA0/1: TX FIFO = {PID byte, payload bytes}, X = payload length (SUP_X)
;   0x20 hsk   send handshake: TX FIFO = {PID byte}
;   0x30 rxp   receive DATA packet (SYNC, PID, payload+CRC16 into the RX FIFO, CRC check at EOP)
;   0x50 rxh   receive handshake packet (SYNC, PID, EOP)
;   0x60 eop   subroutine: SE0 for 2 bit times, J for 1 bit time, release the bus
;   0x68 fin   common tail of the three send routines: EOP, then per ADR register
;              (CFG ADR, host writable): 0 = halt, 1 = continue with rxp, 2 = continue with rxh
; Result markers of the receive routines (engine IRQ n -> IRQ_STATUS bit n+1):
;   IRQ0 ok, IRQ1 CRC bad, IRQ2 no response (timeout), IRQ3 other error (rx error / bad SYNC / no EOP)
;   X holds the received SYNC word (0x80 expected), 0 after a timeout.

            .equ SYNC 0x80

; ---------------------------------------------------------------- token
            .org 0x00
tok:        SET  DAT=1, AUX=0          ; drive J
            CTL  CODERST
            LD   X, SYNC
            XF   TX=X                  ; SYNC  (KJKJKJKK after NRZI)
            XF   TX=FIFO               ; PID byte
            CTL  CRCINIT1              ; CRC5 starts after the PID
            XF   TX=FIFO CRC N=11      ; 7 bit address + 4 bit endpoint, fed to the CRC
            XF   TX=CRC                ; CRC5 (5 bits, complemented, LSB first of the reflected reg)
            WAIT TXIDLE
            JMP  fin

; ---------------------------------------------------------------- data packet
            .org 0x10
dat:        MOV  Y, X                  ; Y = payload length (host preloaded X)
            SET  DAT=1, AUX=0
            CTL  CODERST
            LD   X, SYNC
            XF   TX=X
            XF   TX=FIFO               ; PID byte
            CTL  CRCINIT0              ; CRC16 starts after the PID
            MOV  X, Y
dl:         JMP  XZ, dend              ; zero length packet: no data stage
            XF   TX=FIFO CRC           ; payload byte, fed to the CRC
            JMP  XDEC, dl
dend:       XF   TX=CRC                ; CRC16 (16 bits)
            WAIT TXIDLE
            JMP  fin

; ---------------------------------------------------------------- handshake
            .org 0x20
hsk:        SET  DAT=1, AUX=0
            CTL  CODERST
            LD   X, SYNC
            XF   TX=X
            XF   TX=FIFO               ; PID byte
            WAIT TXIDLE
            JMP  fin

; ---------------------------------------------------------------- receive DATA packet
            .org 0x30
rxp:        LD   X, 0
            XF   RX=X                  ; SYNC word -> X (arms the packet hunt, RX_TMO applies)
            JMP  TMO, noresp
            LD   Y, SYNC
            JMP  XNEY, rerr            ; SYNC must be 0x80
            XF   RX=FIFO               ; PID byte
            CTL  CRCINIT0
rl:         XF   RX=FIFO CRC           ; payload and CRC16 bytes, until EOP
            JMP  EOP, rend
            JMP  rl
rend:       JMP  RXERR, rerr
            JMP  CRCBAD, rbad
            IRQ  0
            HALT
rbad:       IRQ  1
            HALT
noresp:     IRQ  2
            HALT
rerr:       IRQ  3
            HALT

; ---------------------------------------------------------------- receive handshake
            .org 0x50
rxh:        LD   X, 0
            XF   RX=X
            JMP  TMO, noresp
            XF   RX=FIFO               ; PID byte
            XF   RX=DROP               ; next arm must end in EOP (no CRC check for handshakes)
            JMP  EOP, hok
            JMP  rerr
hok:        JMP  RXERR, rerr
            IRQ  0
            HALT

; ---------------------------------------------------------------- end of packet + tail
            .org 0x60
eop:        SET  DAT=0, AUX=0          ; SE0
            WAIT CELLS 2
            SET  DAT=1, AUX=0          ; J
            WAIT CELLS 1
            SET  DAT=Z, AUX=Z          ; release the bus
            RET

            .org 0x68
fin:        CALL eop
            MOV  X, ADR
            JMP  XZ, stop
            LD   Y, 1
            JMP  XEQY, rxp
            JMP  rxh
stop:       HALT
```

Check values (verified in `tb_pe_usb`): SETUP addr 0 ep 0 → wire bytes `2D 00 10`;
GET_DESCRIPTOR data `80 06 00 01 00 00 40 00` → CRC16 bytes `DD 94`.

## 8. Error handling and debugging

| Mechanism | Use |
|---|---|
| `IRQ_ID` (0x012) | Lowest pending enabled source. Bit 15 = valid |
| `IRQ_STATUS` (0x010) | Sticky. Clear by writing 1s |
| `SUP_HALT_MASK` (0x003) | Sources that halt the engine and abort the framers automatically |
| `JMP RXERR / CRCBAD / ARB / TMO / EOP` | Firmware decisions on sticky flags. `CTL CLRERR` clears them |
| `SUP_STATUS` (0x001) | running, stalled, tx_busy, rx_busy, fault, PC[15:8] |
| `SUP_CTRL.STEP` | Single-step one instruction while halted |
| `SUP_X` / `SUP_Y` | Read the engine registers; preload parameters while halted |
| `SUP_CTRL.ABORT` | Cancel framer activity and release DAT/CLK |

## 9. Adding a new protocol

1. Pick R (odd) and CELL (up to 32) for the bit rate: `bit time = R x CELL clocks`. Then place dout_t, cka_t, cki_t and
   samp_t inside the cell.
2. Describe the frame in FMT: bits, order, start, parity, stop, and sync or async.
3. Choose the line coding in LINE: NRZI, stuff_n, differential, SE0, resync, arbitration.
4. Write the parts that are not data (start, stop, turnaround, pauses) with `SET` and `WAIT`, and the decisions with `JMP`.

### 9.1 Worked example: DMX512 stage lighting

DMX512 is serial data at 250 kb/s with 8 data bits and 2 stop bits. A packet starts with a *break* (line low for at
least 92 us) and a *mark after break* (line high for at least 12 us). Then come the start code and the channel values.

**Step 1, time.** One bit is 4 us = 240 clocks at 60 MHz = 15 x 16, so R = 15 and CELL = 16. One cell is one bit, which makes
`WAIT CELLS` count in units of 4 us.

**Step 2 and 3, frame.** 8 bits, LSB first, a start bit, 2 stop bits. No line coding. With the test library:

```python
await p.brg(15)                                                   # R
await p.wr(FMT0, fmt(8, lsb_first=1, stop=2, start=1))
await p.wr(TIM0, tim0(16))                                        # CELL
await p.pads({0: DAT})                                            # data line on PAD0
```

**Step 4, program.** Ten words, the whole of `firmware/dmx512.pasm`:

```
dmx512:     SET  DAT=1              ; idle
            WAIT CELLS 8
            SET  DAT=0              ; break
            WAIT CELLS 25           ; 25 x 4 us = 100 us
            SET  DAT=1              ; mark after break
            WAIT CELLS 4            ; 16 us
send:       XF   TX=FIFO            ; one slot: start bit, 8 data bits, 2 stop bits
            JMP  YDEC, send         ; Y + 1 slots
            WAIT TXIDLE
            HALT
```

The host writes the number of slots - 1 to `SUP_Y`, starts the program and keeps the transmit buffer filled.

### 9.2 Programs for protocols the hardware was not designed for

All are tested at the chip pins, at 60 MHz, against models written from the public standards (`submission/test/`). None needed a
hardware change. The header of each file holds its full host contract.

| Protocol | Program | Words | The idea worth copying |
|---|---|---|---|
| JTAG | `jtag.pasm` | 71 | TCK = CLK, TDI = DAT, TMS = AUX set between frames. The last bit of a scan is its own 1-bit frame, because TMS must change there |
| ARM SWD | `swd.pasm` | 63 | `SET DAT=Z` turns the line around. The 32-bit parity is a CRC of width 1 with polynomial x + 1 |
| WS2812 | `ws2812.pasm` | 8 | Each data bit is sent as 3 cells, 110 or 100. The host expands the bits |
| 1-Wire | `onewire.pasm` | 34 | A read slot is one clock pulse on an open-drain CLK pad, so a whole byte is one `XF` |
| DMX512 | `dmx512.pasm` | 10 | Break and mark are `SET` + `WAIT CELLS` |
| PS/2 | `ps2_rx.pasm` | 6 | The device's clock drives `clk_in` with `stretch_en` on, so the receiver waits for each clock pulse by itself |

### 9.3 What the instruction set cannot do

* No shift, mask or arithmetic except decrement. Data must arrive from the host in the order and grouping the wire needs.
* A `WAIT` argument is at most 255. Use a loop for longer times.
* Bit stuffing reacts to runs of ones only. CAN also stuffs after runs of zeros, so `firmware/sketches/can_tx.pasm` is
  **not** CAN compliant.
* The transmit buffer ignores writes while `SUP_CTRL.GEN` = 0. Set `GEN` before you fill it.
* The program cannot be longer than 128 words, and it must not be changed while it runs.

## 10. Quick reference

* ISA encodings, cycle counts, JMP conditions and WAIT sources: spec section 7 and the assembler reference (03).
* Complete register map with reset values: datasheet section 7.
* Bit rates on the chip (60 MHz): spec section 17.1. Tables for 100 MHz: datasheet section 5. At 50 MHz, halve R or CELL. For example, USB-LS at 50 MHz
  uses R = 11, CELL = 3 (+1.01 %).
