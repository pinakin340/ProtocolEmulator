; =============================================================================
; ws2812.pasm - WS2812B ("NeoPixel") strip driver, one frame of N LEDs then the latch pause
;
; Wire code: 800 kHz, one data bit = 3 cells of 416.7 ns (1.25 us). The engine ISA has no shift or bit
; test, so THE HOST EXPANDS every data bit into 3 symbol bits: 1 -> 110, 0 -> 100 (T1H 833 ns, T0H 417 ns,
; T1L 417 ns, T0L 833 ns). The framer then sends the symbol stream as plain 12-bit words, MSB first.
;   1 LED = 24 data bits (G, R, B, each MSB first) = 72 symbol bits = 6 FIFO words (4 data bits per word).
;   Every word is 12 symbol bits and ends on a symbol boundary, so a refill that comes late leaves the line LOW
;   (a pause, never a stuck-high line). Words are back to back with no gap while the FIFO is fed in time.
;
; Host contract (set up over the host port while the engine is halted):
;   BRG      : R = 5 (BRG_BAUD = 2), BRG_CTRL = 1
;   FMT0     : 12 bits, MSB first, no start / parity / stop   (pe.fmt(12, lsb_first=0))
;   TIM0     : CELL = 5 ticks = 25 clk = 416.7 ns             (pe.tim0(5))
;   pad0     : DAT, push-pull (DATA OUT of the strip is pad 0)
;   TX FIFO  : the symbol words, 8 deep. Host refills over SPI while the frame streams: one word lasts 5 us,
;              a burst of 4 words takes about 16 us to push, so read BUF_STATUS and push when <= 4 are left.
;   Y        : number of words - 1 (SUP_Y, written while halted)
;
; Entry point : pc 0.   Exit : HALT after the latch (line low for about 320 us, data sheet: > 280 us).
;   ENG_HALT (bit 0) is the only status. To send the next frame, push words and run again.
; Program size: 8 words.
; =============================================================================
ws2812:     SET  DAT=0                  ; line low (reset state of the strip)
send:       XF   TX=FIFO                ; one 12-bit word; waits for a free slot and a non-empty FIFO
            JMP  YDEC, send             ; Y+1 words
            WAIT TXIDLE                 ; last symbol is complete (it ends low)
            LD   X, 2
latch:      WAIT CELLS 255              ; 255 cells x 416.7 ns = 106 us
            JMP  XDEC, latch            ; 3 times: 319 us of low in total
            HALT
