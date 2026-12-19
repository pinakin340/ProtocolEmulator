; =============================================================================
; ps2_rx.pasm - PS/2 device-to-host receive: 11-bit frames clocked by the device (10 - 16.7 kHz)
;
; The device owns the clock. One engine instruction receives a whole frame and delivers it as ONE word.
; Method (no edge-by-edge firmware loop): the Tx framer is used as a clock-gated sample counter.
;   * TIM1.stretch_en = 1 with ck_en = 1: ticks are ignored while the framer's own CLK line is 1 and the
;     pad selected as clk_in (the device clock, pad 1) is 0. The framer CLK line is internal here: no pad
;     takes the CLK function, so the chip never drives the PS/2 lines.
;   * One cell = 28 ticks of 2.02 us. The CLK window (cka_t 0, cki_t 27) keeps the line low for the first
;     27 ticks, i.e. 54.5 us of free running; then the next cell cannot start until the device clock is
;     high. 54.5 us lies after the end of every legal high time (<= 50 us) and before the end of every legal
;     period (>= 60 us), so each cell starts on a RISING device clock edge, once per device clock pulse.
;   * Sync Rx samples DATA at phase 0 of each cell, 2 us after the rising edge; PS/2 holds DATA for >= 5 us
;     after that edge. An XF therefore collects exactly one bit per device clock pulse.
;
; Host contract (set while the engine is halted):
;   BRG      : R = 121 (BRG_BAUD = 60), BRG_CTRL = 1
;   FMT0     : 11 bits, LSB first, sync                       (pe.fmt(11, lsb_first=1))
;   TIM0     : CELL 28, dout_t 0, samp_t 0                     (pe.tim0(28, 0, 0))
;   TIM1     : cka_t 0, cki_t 27, ck_base 1, ck_en 1, stretch 1 (pe.tim1(0, 27, 1, 1, 1))
;   pads     : PAD0 and PAD1 stay Hi-Z (reset state). IN_SEL: dat_in = 0 (DATA), clk_in = 1 (CLOCK)
;   Y        : number of frames - 1 (SUP_Y)
;   RX FIFO  : one word per frame (8 deep, the host pops them):
;              bit 0 = start (must be 0), bits 8:1 = data D0..D7, bit 9 = parity (odd), bit 10 = stop (must be 1).
;              The HOST checks start, stop and odd parity.
; Frames must be at least 100 us apart (the framer needs about 55 us to finish its last cell).
;
; Entry point : pc 0.   Exit: IRQ 1 (ENG_IRQ1) and HALT after Y+1 frames.
; Program size: 6 words.
; =============================================================================
ps2_rx:     SET  CLK=Z                  ; internal CLK line = 1 (gates the framer ticks)
frame:      WAIT PIN 1, 0               ; device pulls the clock low: a frame has started
            XF   RX=FIFO                ; 11 bits, one per device clock pulse, sampled right after the rising edge
            JMP  YDEC, frame
            IRQ  1
            HALT
