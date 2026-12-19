; =============================================================================
; ethernet_10bt.pasm - 10BASE-T half duplex: link pulses, transmit and receive (60 MHz clock)
;
; Wire code: 10 Mb/s Manchester. One bit = 100 ns = 6 clk = two half-bit cells of 3 clk (CELL 3, R 1).
;   IEEE 802.3 Manchester: the first half of a bit carries the complement, the second half the bit
;   (1 = low -> high in the middle). Bytes go LSB first. TD+ is DAT, TD- is AUX (LINE.diff_en: AUX = ~DAT).
;   Idle is TD+ = TD- = 0 (no differential voltage). A frame ends with TP_IDL: TD+ high for >= 250 ns.
;
; The engine has no shift or logic instructions, so THE HOST DOES THE MANCHESTER CODE and the CRC-32
; (the CRC unit is at most 16 bits wide):
;   transmit: every byte b becomes one 16-bit word W, W[2i] = ~b[i], W[2i+1] = b[i]. 0x55 -> 0x6666,
;             SFD 0xD5 -> 0xA666. The 7 preamble words come from ADR, the host does not push them.
;   receive : the Rx framer returns the raw half-bit samples, 8 per word (packet mode, no NRZI,
;             resync on every edge). Sample 0 of the first word is the second half of a preamble 1,
;             so bit i of the stream is sample 2i. The host finds the SFD and checks every pair.
;             Words of 8 samples make sure that the part of the last word that EOP discards holds only
;             TP_IDL samples, for any TP_IDL of 250 ns or more (16-sample words can lose FCS bits).
;
; Host contract (set while the engine is halted, before RUN):
;   BRG      : R = 1 (BRG_BAUD = 0), BRG_CTRL = 1               -> one tick per clk
;   FMT0     : 16 bits, LSB first, no start / parity / stop      (0x001F, transmit words)
;   FMT1     : 8 bits, LSB first, rx_async, rx_pkt               (0x0C17, receive words)
;   TIM0     : CELL 3, dout_t 0, samp_t 1                        (0x0402)
;   LINE     : diff_en, se0_en, resync_en, rx_idle_lvl 0         (0x0130)
;   ADR      : 0x6666 (Manchester word of the preamble byte 0x55)
;   RX_TMO   : 30 ticks (a pulse that is not followed by a frame, such as a link pulse, ends the receive)
;   pads     : PAD0 = DAT (TD+), PAD1 = AUX (TD-), push-pull. IN_SEL dat_in = RD+ pad, aux_in = RD- pad
;   TX FIFO  : per frame: one length word L = number of bytes after the SFD (FCS included),
;              then the SFD word 0xA666, then L byte words. The host refills while the frame streams
;              (one word lasts 48 clk = 800 ns). An empty FIFO in the middle of a frame breaks the frame.
;   RX FIFO  : the sample words of a frame, then 0x0000 as end marker (never a valid sample word:
;              samples 1 and 2 of a word are the two halves of one bit and always differ).
;              The host drains it while the frame streams (one word every 24 clk = 400 ns).
;
; Timing (all at 60 MHz):
;   link pulse     : 6 clk = 100 ns, every 959 175 clk = 15.99 ms (802.3: 16 +- 8 ms)
;   idle loop      : RD+ is polled at least every 3 clk, the TX FIFO every 16 clk
;   after transmit : TP_IDL = 6 half-bits high (+ 2 clk) = 333 ns, then 192 cells = 9.6 us of idle
;                    before the next frame (inter-frame gap)
;
; Limits: half duplex, no collision detection, no link-integrity state machine.
; Entry point: pc 0. Runs until the host halts it. Program size: 50 words.
; =============================================================================
.equ GAP_OUTER, 233             ; 234 passes x 4099 clk + 9 clk = 959 175 clk between link pulses

eth:        SET  3, 0, 0                ; DAT and AUX level 0 while still released (no glitch)
            SET  DAT=0, AUX=0           ; idle: TD+ = TD- = 0
nlp:        SET  DAT=1                  ; normal link pulse: TD+ high, TD- low
            WAIT CYCLES 4               ; 1 + 5 clk = 100 ns
            SET  DAT=0
gap:        LD   X, GAP_OUTER
gap_o:      JMP  DATH, rx
            LD   Y, 255
gap_i:      JMP  DATH, rx               ; 16 clk per pass, RD+ polled every 2 clk
            JMP  TXNE, tx
            JMP  DATH, rx
            NOP
            JMP  DATH, rx
            NOP
            JMP  DATH, rx
            NOP
            JMP  DATH, rx
            NOP
            JMP  DATH, rx
            NOP
            JMP  DATH, rx
            NOP
            JMP  DATH, rx
            JMP  YDEC, gap_i
            JMP  XDEC, gap_o
            JMP  nlp

; ---- transmit one frame -------------------------------------------------------
tx:         PULL                        ; X = L = byte words that follow the SFD
            LD   Y, 6
tx_pre:     XF   TX=ADR                 ; 7 preamble bytes, back to back
            JMP  YDEC, tx_pre
tx_body:    XF   TX=FIFO                ; SFD, then the L byte words
            JMP  XDEC, tx_body
            XF   TX=X N=6               ; X = 0xFFFF after the loop: TP_IDL, TD+ high
            WAIT TXIDLE
            SET  DAT=0, AUX=0           ; idle
            WAIT CELLS 192              ; inter-frame gap
            JMP  gap

; ---- receive one frame --------------------------------------------------------
rx:         CTL  CLRERR
            LD   Y, 0                   ; Y = 1 once a word has been stored
rx_w:       XF   RX=FIFO P=1            ; 8 half-bit samples -> RX FIFO, or EOP, or hunt timeout
            JMP  TMO, rx_end
            JMP  EOP, rx_end
            LD   Y, 1
            JMP  rx_w
rx_end:     CTL  CLRERR                 ; EOP also raises FRAME_ERR: TP_IDL is not a whole word
            JMP  YDEC, rx_mark
            JMP  gap                    ; nothing stored (link pulse, noise)
rx_mark:    LD   X, 0
            PUSH                        ; end marker 0x0000
            JMP  gap
