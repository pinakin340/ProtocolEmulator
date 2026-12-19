; =============================================================================
; jtag.pasm - JTAG (IEEE 1149.1) master: TAP reset, IDCODE, IR scan + DR scan
;
; Host contract (set up over the SPI port while the engine is halted):
;   pads     : PAD0 = TCK (fsel CLK), PAD1 = TMS (fsel AUX), PAD2 = TDI (fsel DAT), all push-pull;
;              PAD3 = TDO (released, Hi-Z); IN_SEL dat_in = 3. TMS and TDI change while TCK is low,
;              the target samples them on the TCK rise; TDO is sampled in the middle of the high phase.
;   timing   : BRG every clock (R = 1), CELL 16 -> TCK = 3.75 MHz. TIM0 dout_t = 0, samp_t = 10,
;              TIM1 cka_t = 8, cki_t = 0, ck_base = 0, ck_en = 1 (TCK idles low, SPI mode 0 timing).
;   FMT0     : 16 bit, LSB first, no start / parity / stop, sync.      (data register scans)
;   FMT1     : same, but nbits = IRLEN - 1 (IRLEN = 2 .. 17).          (instruction register scans)
;   FIFO     : the TX region holds 8 words, the RX region 8 words (BUF_SPLIT default).
;              A scan of 32 bits is three words: [bits 15..0] [bits 30..16 (15 bits)] [bit 31],
;              an IR scan is two words: [IR bits IRLEN-2..0] [IR bit IRLEN-1]. The last bit is a word of
;              its own because it is shifted together with TMS = 1 (the engine has no shift or mask).
;
; Start addresses (SUP_START_PC):
;   0  TAP reset (TMS high 5 clocks), Run-Test/Idle, read the 32 bit IDCODE register.
;        TX FIFO : nothing (TDI = 1)                        RX FIFO : 3 words, IDCODE
;   1  IR scan, then a 32 bit DR scan (the TAP must be in Run-Test/Idle, e.g. after entry 0 or 3)
;        TX FIFO : 2 IR words, 3 DR words                   RX FIFO : 2 IR capture words, 3 DR words
;   2  32 bit DR scan only (IR stays as it is)
;        TX FIFO : 3 DR words                               RX FIFO : 3 DR words
;   3  TAP reset only, ends in Run-Test/Idle
; The TAP is left in Run-Test/Idle, TCK low, TMS low.
;
; Exit status: ENG_IRQ0 (IRQ_STATUS bit 1) = done, always followed by ENG_HALT (bit 0).
; There is no error exit: JTAG has no acknowledge. An unconnected TDO reads 1.
;
; Subroutines never call other subroutines (single link register).
; =============================================================================
entry_idcode: JMP  idcode               ; pc 0
entry_scan:   JMP  ir_dr                ; pc 1
entry_dr:     JMP  dr_only              ; pc 2
entry_reset:  JMP  reset_only           ; pc 3

idcode:      CALL tap_reset
             CALL dr_read               ; DR = IDCODE after reset, TDI = 1
             JMP  done
ir_dr:       SET  DAT=1, AUX=0, CLK=0   ; Run-Test/Idle assumed
             CALL ir_scan
             CALL dr_scan
             JMP  done
dr_only:     SET  DAT=1, AUX=0, CLK=0
             CALL dr_scan
             JMP  done
reset_only:  CALL tap_reset
done:        IRQ  0
             HALT

; ---- tap_reset: five TCK with TMS = 1 reach Test-Logic-Reset from any state, then Run-Test/Idle ----
tap_reset:   SET  DAT=1, AUX=1, CLK=0
             XF   N=5                   ; clock only, TDI = 1
             WAIT TXIDLE                ; TCK low again before TMS may change
             SET  AUX=0
             XF   N=1                   ; TMS = 0: Run-Test/Idle
             WAIT TXIDLE
             RET

; ---- ir_scan: Run-Test/Idle -> Shift-IR -> shift IRLEN bits -> Update-IR -> Run-Test/Idle ----
ir_scan:     SET  AUX=1
             XF   N=2                   ; Select-DR-Scan, Select-IR-Scan
             WAIT TXIDLE
             SET  AUX=0
             XF   N=2                   ; Capture-IR, Shift-IR
             XF   TX=FIFO RX=FIFO P=1   ; IRLEN-1 bits (FMT1), TMS = 0
             WAIT TXIDLE
             SET  AUX=1
             XF   TX=FIFO RX=FIFO P=1 N=1 ; last IR bit with TMS = 1: Exit1-IR
             XF   N=1                   ; TMS = 1: Update-IR
             WAIT TXIDLE
             SET  AUX=0
             XF   N=1                   ; TMS = 0: Run-Test/Idle
             WAIT TXIDLE
             RET

; ---- dr_scan: Run-Test/Idle -> Shift-DR -> 32 bits from / to the FIFOs -> Update-DR -> Run-Test/Idle ----
dr_scan:     SET  AUX=1
             XF   N=1                   ; Select-DR-Scan
             WAIT TXIDLE
             SET  AUX=0
             XF   N=2                   ; Capture-DR, Shift-DR
             XF   TX=FIFO RX=FIFO       ; bits 15..0 (FMT0 nbits = 16)
             XF   TX=FIFO RX=FIFO N=15  ; bits 30..16
             WAIT TXIDLE
             SET  AUX=1
             XF   TX=FIFO RX=FIFO N=1   ; bit 31 with TMS = 1: Exit1-DR
             XF   N=1                   ; TMS = 1: Update-DR
             WAIT TXIDLE
             SET  AUX=0
             XF   N=1                   ; TMS = 0: Run-Test/Idle
             WAIT TXIDLE
             RET

; ---- dr_read: the same scan with TDI = 1 and nothing from the TX FIFO (IDCODE read) ----
dr_read:     SET  AUX=1
             XF   N=1
             WAIT TXIDLE
             SET  AUX=0
             XF   N=2
             XF   RX=FIFO
             XF   RX=FIFO N=15
             WAIT TXIDLE
             SET  AUX=1
             XF   RX=FIFO N=1
             XF   N=1
             WAIT TXIDLE
             SET  AUX=0
             XF   N=1
             WAIT TXIDLE
             RET
