; =============================================================================
; swd.pasm - ARM SWD (serial wire debug) host: line reset, JTAG-to-SWD switch, DP / AP read and write
;
; Host contract (set up over the SPI port while the engine is halted):
;   pads     : PAD0 = SWCLK (fsel CLK), PAD1 = SWDIO (fsel DAT, push-pull, driven only while the
;              engine has oe = 1); IN_SEL dat_in = 1 (the same pad). SWDIO needs a pull-up (the pads have one).
;   timing   : BRG every clock (R = 1), CELL 16 -> SWCLK = 3.75 MHz. TIM0 dout_t = 0, samp_t = 8,
;              TIM1 cka_t = 8, cki_t = 0, ck_base = 0, ck_en = 1. The host changes SWDIO after the SWCLK fall,
;              the target samples on the rise; target data is sampled on the SWCLK rise.
;   FMT0     : 16 bit, LSB first, no start / parity / stop, sync.
;   CRC1     : the CRC unit makes the 32 bit parity: CRC1_CFG = 0 (width 1), CRC1_POLY = 1, CRC1_INIT = 0,
;              CRC1_XOR = 0, CRC1_RES = 0 (x + 1 is the even parity of the bits fed in).
;   FIFO     : TX region 8 words, RX region 8 words (BUF_SPLIT default).
;
; Start addresses (SUP_START_PC), one operation per run:
;   0  init: line reset (64 clocks high), JTAG-to-SWD select 0xE79E, line reset, 8 idle clocks low.
;        No FIFO use. Exit ENG_IRQ1.
;   1  read  : TX FIFO = request packet (8 bit word, the host computes its parity: 0xA5 = read DPIDR)
;        RX FIFO = [ACK] and, if ACK = OK: [data 15..0] [data 31..16] [parity bit as received]
;   2  write : TX FIFO = request packet, [data 15..0], [data 31..16]; the parity bit is made by the CRC unit
;        RX FIFO = [ACK]
;   ACK word : 1 = OK, 2 = WAIT, 4 = FAULT (ACK[0] is the first bit on the wire), 7 = nobody answered.
;   After WAIT / FAULT the data words of a write stay in the TX FIFO (host: FLUSH_TX before a retry).
;
; Exit status (host reads IRQ_STATUS after the engine halted, ENG_HALT always set):
;   ENG_IRQ0 (bit 1) : ACK was not OK (WAIT / FAULT / none), nothing else was transferred
;   ENG_IRQ1 (bit 2) : transaction done, ACK = OK (and for a read the parity bit was right)
;   ENG_IRQ2 (bit 3) : read data parity error (the data words are in the RX FIFO anyway)
; The line ends with SWDIO driven low after 8 idle clocks, SWCLK low.
;
; Subroutines never call other subroutines (single link register).
; =============================================================================
        .equ ACK_OK 1
entry_init: JMP  init                   ; pc 0
entry_rd:   JMP  read                   ; pc 1
entry_wr:   JMP  write                  ; pc 2

; ---- init: line reset, JTAG-to-SWD sequence 0xE79E (LSB first), line reset, idle ----
init:       SET  DAT=1, CLK=0           ; SWDIO high (driven), SWCLK low
            CALL line_reset
            LD   X, 0x9E                ; 0xE79E, low byte first
            XF   TX=X N=8
            LD   X, 0xE7
            XF   TX=X N=8
            CALL line_reset
            CALL idle
            IRQ  1
            HALT

; ---- read: request, turnaround, ACK, 32 data bits, parity, turnaround ----
read:       CALL request                ; X = ACK, pushed to the RX FIFO
            JMP  XNEY, bad_ack
            CTL  CRCINIT1               ; parity accumulator = 0
            XF   RX=FIFO CRC            ; data 15..0
            XF   RX=FIFO CRC            ; data 31..16
            XF   RX=FIFO CRC N=1        ; parity bit: all 33 bits together must give an even count
            XF   N=1                    ; turnaround clock, the target releases SWDIO
            WAIT TXIDLE
            JMP  CRCBAD, par_err
            CALL idle
            IRQ  1
            HALT
par_err:    CALL idle
            IRQ  2
            HALT

; ---- write: request, turnaround, ACK, turnaround, 32 data bits, parity ----
write:      CALL request
            JMP  XNEY, bad_ack
            XF   N=1                    ; turnaround clock, the target released SWDIO after the ACK
            WAIT TXIDLE
            SET  DAT=0                  ; the host drives again
            CTL  CRCINIT1
            XF   TX=FIFO CRC            ; data 15..0
            XF   TX=FIFO CRC            ; data 31..16
            XF   TX=CRC                 ; parity bit from the CRC unit
            CALL idle
            IRQ  1
            HALT

; ---- ACK not OK: turnaround clock, host drives again, report ----
bad_ack:    XF   N=1
            CALL idle
            IRQ  0
            HALT

; ---- request: 8 packet bits, turnaround, 3 ACK bits -> X (also pushed to the RX FIFO), Y = ACK_OK ----
request:    SET  DAT=0, CLK=0           ; host drives SWDIO (low), SWCLK idles low
            XF   TX=FIFO N=8            ; start, APnDP, RnW, A2, A3, parity, stop, park
            WAIT TXIDLE
            SET  DAT=Z                  ; release SWDIO: the turnaround clock comes with nobody driving
            XF   N=1
            XF   RX=X N=3               ; ACK[0] .. ACK[2] -> X
            PUSH                        ; the host sees the ACK
            LD   Y, ACK_OK
            RET

; ---- line_reset: 64 clocks with SWDIO high (at least 50 are needed) ----
line_reset: LD   Y, 3
lr_loop:    XF                          ; 16 clocks, SWDIO = 1
            JMP  YDEC, lr_loop          ; Y = 3 .. 0: four passes
            RET

; ---- idle: wait for the last clock, drive SWDIO low, 8 idle clocks ----
idle:       WAIT TXIDLE
            SET  DAT=0
            LD   X, 0
            XF   TX=X N=8
            WAIT TXIDLE
            RET
