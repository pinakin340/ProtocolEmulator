; =============================================================================
; dmx512.pasm - DMX512-A transmitter: one packet = break, mark after break, start code + channels
;
; Wire: 250 kb/s, one slot = start bit (0), 8 data bits LSB first, 2 stop bits (1) = 11 bits = 44 us.
;   break 100 us low (>= 92), mark after break 16 us (>= 12), slots back to back (no gap while the FIFO is fed).
;   A mark of 32 us before the break is generated first. DE / RE of an RS-485 driver is not part of the chip.
;
; Host contract (set while the engine is halted):
;   BRG      : R = 15 (BRG_BAUD = 7), BRG_CTRL = 1       -> tick 0.25 us
;   FMT0     : 8 bits, LSB first, start bit, 2 stop bits   (pe.fmt(8, lsb_first=1, stop=2, start=1))
;   TIM0     : CELL = 16 ticks = 240 clk = 4.0 us          (pe.tim0(16))
;   pad0     : DAT, push-pull
;   TX FIFO  : slot 0 = start code (0 for dimmer data), then the channel bytes. 8 deep; the host refills
;              over SPI while the packet streams (one slot lasts 44 us).
;   Y        : number of slots - 1 (start code + channels, SUP_Y)
;
; Entry point : pc 0.   Exit : HALT after the last stop bits (line high). One packet per run.
; Program size: 10 words.
; =============================================================================
dmx512:     SET  DAT=1                  ; idle mark
            WAIT CELLS 8                ; 32 us mark before break
            SET  DAT=0                  ; break
            WAIT CELLS 25               ; 100 us
            SET  DAT=1                  ; mark after break
            WAIT CELLS 4                ; 16 us
send:       XF   TX=FIFO                ; one slot; waits for the FIFO (line stays high = mark)
            JMP  YDEC, send
            WAIT TXIDLE
            HALT
