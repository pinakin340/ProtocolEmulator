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
