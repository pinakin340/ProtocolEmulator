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
